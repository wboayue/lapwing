# ARK FPV firmware: a nested workspace, built from its own dir so its .cargo/config.toml applies
fw := "firmware/ark-fpv"
fw_bin := "ark-fpv.bin"

# Builds every workspace crate
build:
    cargo build --workspace

# Runs tests
test:
    cargo test --workspace --all-features

# Clippy and rustdoc with warnings as errors (as CI does)
lint:
    cargo clippy --workspace --all-targets --all-features -- -D warnings
    RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps

# Builds the no_std core (plain, `testing`, `serde`, `param-metadata`, `fusion-nav`), link, and sim crates for a bare-metal target, and the firmware, its formatting checked (CI also runs clippy on the firmware and checks its size and stack)
embedded: && fw-build
    cd {{fw}} && cargo fmt --check
    rustup target add thumbv7em-none-eabihf
    cargo build -p lapwing --target thumbv7em-none-eabihf
    cargo build -p lapwing --features testing --target thumbv7em-none-eabihf
    cargo build -p lapwing --features serde --target thumbv7em-none-eabihf
    cargo build -p lapwing --features param-metadata --target thumbv7em-none-eabihf
    cargo build -p lapwing --features fusion-nav --target thumbv7em-none-eabihf
    cargo build -p lapwing-link --target thumbv7em-none-eabihf
    cargo build -p lapwing-link --features testing --target thumbv7em-none-eabihf
    cargo build -p lapwing-drivers --target thumbv7em-none-eabihf
    cargo build -p lapwing-sim --target thumbv7em-none-eabihf

# Release build of the ARK FPV firmware (default features: `link-native`, the USB link); `features` replaces the defaults, so `just fw-build bench-armed` builds the stub armed, without the link, for timing checks
fw-build features="":
    cd {{fw}} && cargo build --release {{ if features != "" { "--no-default-features --features " + features } else { "" } }}

# Flash/RAM usage of the firmware (needs cargo-binutils + llvm-tools), then its largest stack frames
fw-size: fw-build
    cd {{fw}} && cargo size --release
    cd {{fw}} && ./stack-frames.sh 5

# Firmware as a raw binary for DFU, built with `features` as `fw-build` takes them
fw-bin features="": (fw-build features)
    cd {{fw}} && cargo objcopy --release {{ if features != "" { "--no-default-features --features " + features } else { "" } }} -- -O binary {{fw_bin}}

# Flash over USB DFU, no hands on the board; exits 0 back up, 1 no DFU or a write failed, 2 not back (replug)
fw-flash features="": (fw-bin features)
    #!/usr/bin/env bash
    # A board running the firmware is asked into DFU (`fc_diag dfu`: through a running pilot, else
    # on its USB port directly; failing both, the 1200-baud touch, which needs no protocol, so a
    # host on another PROTOCOL_VERSION than the board still reaches it), flashed one 128 KB sector
    # per dfu-util call, and booted by the watchdog its DFU entry armed
    # (docs/findings/ark-fpv-dfu.md). A DFU entered with BOOT0 arms no watchdog: after flashing,
    # replug.
    set -euo pipefail
    bin={{fw}}/{{fw_bin}}
    # One look, at most 3 s: dfu-util -l can hang while the device drops off USB. grep reads all
    # of it: `grep -q` stops at the match, and dfu-util's SIGPIPE then fails the pipeline.
    dfu_up() { perl -e 'alarm 3; exec @ARGV' dfu-util -l 2>/dev/null | grep "0483:df11" >/dev/null; }
    # The board's USB port, found by its VID:PID (1209:0001), never another CDC device's: a touch
    # there would reset that device. Empty when the board isn't on USB. awk reads to the end: an
    # early exit would fail ioreg with SIGPIPE, and the pipeline with it.
    board_port() {
        if command -v ioreg >/dev/null; then
            ioreg -r -c IOUSBHostDevice -l -w0 | awk '
                /^\+-o/ { vid = ""; pid = "" }
                /"idVendor" = / && vid == "" { vid = $NF }
                /"idProduct" = / && pid == "" { pid = $NF }
                /"IOCalloutDevice" = / && vid == 4617 && pid == 1 && !found { gsub(/"/, "", $NF); print $NF; found = 1 }'
            return
        fi
        for p in /dev/ttyACM*; do
            [ -e "$p" ] || continue
            props=$(udevadm info -q property -n "$p" 2>/dev/null || true)
            if grep -qx "ID_VENDOR_ID=1209" <<<"$props" && grep -qx "ID_MODEL_ID=0001" <<<"$props"; then
                echo "$p"; return
            fi
        done
    }
    # Waits up to $2 s for $1 to succeed; 1 if it never does.
    wait_for() {
        local end=$(( $(date +%s) + $2 ))
        until $1; do
            if [ $(date +%s) -ge $end ]; then return 1; fi
            sleep 0.5
        done
    }
    firmware_up() { [ -n "$(board_port)" ]; }
    # Opens $1 at 1200 baud and closes it: the firmware's bootloader touch.
    touch_1200() { stty -f "$1" 1200 2>/dev/null || stty -F "$1" 1200; }

    if ! dfu_up; then
        echo ">>> Asking the board into DFU"
        if ! cargo run -q --bin fc_diag -- dfu; then
            port=$(board_port)
            if [ -z "$port" ]; then
                echo ">>> No board on USB. Hold BOOT0 while plugging it in, then run this again."
                exit 1
            fi
            if ! cargo run -q --bin fc_diag -- --serial "$port" dfu; then
                echo ">>> No answer on $port: trying the 1200-baud touch"
                touch_1200 "$port" || true
            fi
        fi
        if ! wait_for dfu_up 15; then
            echo ">>> No DFU device (0483:df11) within 15 s: the board is armed, a pilot holds its port,"
            echo ">>> or its firmware predates the touch. Hold BOOT0 while plugging it in, then run this again."
            exit 1
        fi
    fi

    # The ROM resets the watchdog's countdown once per dfu-util call, not during the writes, so
    # each call stays inside its ~35 s window: one 128 KB sector (23-24 s measured).
    sector_bytes=131072
    window_warn_s=30
    parts=$(mktemp -d)
    split -b $sector_bytes "$bin" "$parts/sector_"
    sectors=("$parts"/sector_*)
    for i in "${!sectors[@]}"; do
        addr=$(printf "0x%08x" $(( 0x08000000 + i * sector_bytes )))
        # The last call leaves DFU; the ROM's leave hangs on this board, and the watchdog
        # resets it into the new firmware.
        [ $i -eq $(( ${#sectors[@]} - 1 )) ] && addr="$addr:leave"
        start=$(date +%s)
        log=$(dfu-util -a 0 -s "$addr" -D "${sectors[$i]}" 2>&1 || true)
        took=$(( $(date +%s) - start ))
        # dfu-util exits non-zero after the leave even when the write was good: judge by the
        # download line.
        if ! grep -qE "Download done|File downloaded successfully" <<<"$log"; then
            echo "$log"; echo ">>> FLASH FAILED at sector $i ($addr)."; exit 1
        fi
        echo ">>> Sector $i written in ${took} s"
        if [ $took -gt $window_warn_s ]; then
            echo ">>> WARNING: sector $i took ${took} s, near the watchdog's ~35 s window (docs/findings/ark-fpv-dfu.md)."
        fi
    done
    rm -rf "$parts"

    echo ">>> Waiting for the firmware (the watchdog resets the board within ~35 s)"
    if wait_for firmware_up 60; then
        echo ">>> Flashed; the firmware is back on $(board_port)."
    else
        echo ">>> Flashed, but the firmware isn't back on USB: replug the board (DFU entered with BOOT0 arms no watchdog)."
        exit 2
    fi

# Lists TODO(#n) markers in Rust sources whose issue is closed (needs gh); fails if any
todo-check:
    #!/usr/bin/env bash
    set -euo pipefail
    open=$(gh issue list --state open --limit 1000 --json number -q '.[].number')
    stale=0
    while IFS= read -r hit; do
        n=$(sed -E 's/.*TODO\(#([0-9]+)\)$/\1/' <<<"$hit")
        if ! grep -qx "$n" <<<"$open"; then echo "closed: $hit"; stale=1; fi
    done < <(grep -rnoE --include='*.rs' --exclude-dir=target 'TODO\(#[0-9]+\)' crates firmware || true)
    exit $stale

# Nightly pinned for llvm-cov's branch coverage, which needs `-Z coverage-options=branch`
coverage_toolchain := "nightly-2026-10-06"

# Line and branch coverage of the workspace's tests (cargo-llvm-cov); examples and firmware excluded: tests never run them. Default: HTML at target/llvm-cov/html/index.html; CI passes `--lcov --output-path coverage/lcov.info`
cover *ARGS="--html":
    rustup toolchain install {{coverage_toolchain}} --profile minimal --component llvm-tools-preview
    cargo +{{coverage_toolchain}} llvm-cov --profile coverage --workspace --all-features --branch --locked --ignore-filename-regex '(^|/)(firmware|examples)/' {{ARGS}}

# Joystick-flown quadcopter in RealFlight (--airframe quadcopter-x, quail-x4), params and telemetry over the native link for `just bridge`, e.g. `just fly-manual --host 192.168.1.20:8080` or `just fly-manual --record flight.csv`
fly-manual *ARGS:
    cargo run -p lapwing-sitl-realflight --example copter-manual-realflight -- {{ARGS}}

# Joystick-flown eXplora VTOL tailsitter hover in RealFlight, e.g. `just fly-tailsitter --record hover.csv`
fly-tailsitter *ARGS:
    cargo run -p lapwing-sitl-realflight --example tailsitter-manual-realflight -- {{ARGS}}

# Scripted eXplora VTOL tailsitter hover flight in RealFlight; args: [script.csv] [--host host:port] [--end hold|loop|land]
fly-tailsitter-auto *ARGS:
    cargo run -p lapwing-sitl-realflight --example tailsitter-auto-realflight -- {{ARGS}}

# Scripted Titan Cobra VTOL quadplane flight in RealFlight; args: [script.csv] [--host host:port] [--end hold|loop|land] [--record csv] [--estimator fusion-nav [--gnss-loss-at-s s]]
fly-quadplane-auto *ARGS:
    cargo run -p lapwing-sitl-realflight --example quadplane-auto-realflight -- {{ARGS}}

# Quadcopter in RealFlight (--airframe quadcopter-x, quail-x4) flown from the native link, holding when the link goes quiet; drive it with `just link-pilot`
fly-companion *ARGS:
    cargo run -p lapwing-sitl-realflight --example copter-companion-realflight -- {{ARGS}}

# Hardware in the loop: the ARK FPV flashed with `just fw-flash hil` flies a QuadCopterX in RealFlight (--board <port>; --bench: no RealFlight; --gyro-noise-radps <rms>), set to the airframe's params first; drive it with `just link-pilot` or `just pilot` + QGC
fly-hil *ARGS:
    cargo run --release -p lapwing-sitl-realflight --example hil-realflight -- {{ARGS}}

# eXplora tailsitter in RealFlight flown from the link, transitions included; pair with `just bridge --vehicle-type tailsitter` and QGC
fly-tailsitter-companion *ARGS:
    cargo run -p lapwing-sitl-realflight --example tailsitter-companion-realflight -- {{ARGS}}

# Autotune of the rate and angle loops in RealFlight (--airframe quadcopter-x, quail-x4, titan-cobra, explora): climbs to the hover point, tunes, prints the gains, lands; e.g. `just fly-autotune --step-test`
fly-autotune *ARGS:
    cargo run -p lapwing-sitl-realflight --example copter-autotune-realflight -- {{ARGS}}

# Plays the companion for `just fly-companion`: heartbeats, arm, a scripted waypoint flight (`--autotune`: an autotune after the hover, then land; `--flip-degps`: a body-rate flip, then the stream cut); Ctrl-C to go quiet
link-pilot *ARGS:
    cargo run --bin link_pilot -- {{ARGS}}

# The companion's program: owns the flight controller's link and serves QGC through the bridge (`--json`: events on stdout; `GET /status`, `GET /events`; `POST /arm`, `POST /disarm` with no QGC), e.g. `just pilot --gcs udpout:192.168.1.20:14550`
pilot *ARGS:
    cargo run -p lapwing-pilot -- {{ARGS}}

# `just pilot`, under the name the docs and `fc-diag` use for the MAVLink side
bridge *ARGS:
    cargo run -p lapwing-pilot -- {{ARGS}}

# The flight controller's diagnostics through `just bridge`: health, crash, raw, reboot, dfu, mag-cal, params, params-save, params-erase, log, stages (`--reset`: zeroed after the read), arm (held `--hold-s`, 120, then disarmed), disarm, autotune start|stop (`--json`: as data); e.g. `just fc-diag health`
fc-diag *ARGS:
    cargo run --bin fc_diag -- {{ARGS}}

# The board suite on an attached ARK FPV (#820): the board, each sensor, and the estimate against their bands, through `just pilot` or `--serial <port>` (also the link checks); guided tilts and a turn on stderr (`--auto`: none, the board flat and still; `--pose <flat|right-edge-up|nose-up|turn>`: that step alone; `--pose-timeout-s`: each pose's wait, 20; `--gnss`: a fix required; `--json`: as data); exits 0 all pass, 1 a check failed, 3 no answer
board-check *ARGS:
    cargo run --bin fc_diag -- board-check {{ARGS}}

# Scripted figure-eight in RealFlight; args: [script.csv] [--airframe quadcopter-x|quail-x4] [--host host:port] [--end hold|loop|land] [--estimator complementary|fusion-nav] [--fly-on truth|estimate]
fly-auto *ARGS:
    cargo run -p lapwing-sitl-realflight --example copter-auto-realflight -- {{ARGS}}

# Joystick-flown Alia 250 in X-Plane (hover, D-pad Right plane, Left copter), params and telemetry over the native link for `just bridge`, e.g. `just fly-xplane --record flight.csv` or `just fly-xplane --host oya.local:49000`
fly-xplane *ARGS:
    cargo run --release -p lapwing-sitl-xplane --example quadplane-manual-xplane -- {{ARGS}}

# Alia 250 in X-Plane through a waypoint script with plane legs (default flights/alia_transition_lap.csv), e.g. `just fly-xplane-auto --end land --record lap.csv --param TRAN_ASPD_MIN=40`
fly-xplane-auto *ARGS:
    cargo run --release -p lapwing-sitl-xplane --example quadplane-auto-xplane -- {{ARGS}}

# Alia 250 in X-Plane flown from the native link (QGC through `just pilot --vehicle-type quadplane --origin <logged origin>`, or `just link-pilot`), holding when the link goes quiet, e.g. `just fly-xplane-companion --record flight.csv`
fly-xplane-companion *ARGS:
    cargo run --release -p lapwing-sitl-xplane --example copter-companion-xplane -- {{ARGS}}

# Autotune of a VTOL's plane side in RealFlight (--airframe explora|titan-cobra): flies into plane flight at 100 m, tunes roll and pitch from an attitude hold, flies home, lands; e.g. `just fly-plane-autotune --stages none --step-test`
fly-plane-autotune *ARGS:
    cargo run -p lapwing-sitl-realflight --example plane-autotune-realflight -- {{ARGS}}

# Autotune of the Alia 250's hover in X-Plane: climbs to 20 m over the spawn, tunes, prints the gains, lands; e.g. `just fly-xplane-autotune --stages none --step-test`
fly-xplane-autotune *ARGS:
    cargo run --release -p lapwing-sitl-xplane --example copter-autotune-xplane -- {{ARGS}}

# Autotune of the Alia 250's cruise side in X-Plane: plane flight 6 km offshore from Oceano, an attitude hold, roll then pitch by the plane design, home, land; e.g. `just fly-xplane-plane-autotune --stages none --step-test`
fly-xplane-plane-autotune *ARGS:
    cargo run --release -p lapwing-sitl-xplane --example plane-autotune-xplane -- {{ARGS}}

# Lift-engine sweep of a multirotor on the X-Plane runway: yaw sign per diagonal, liftoff throttle, motor lag, moment response, e.g. `just xplane-sweep --output sweep.csv`
xplane-sweep *ARGS:
    cargo run --release -p lapwing-sitl-xplane --example engine-sweep-xplane -- {{ARGS}}

# Raw X-Plane state to CSV while flown with X-Plane's own controls (no override), e.g. `just capture-xplane --host oya.local:49000 --output roll.csv`
capture-xplane *ARGS:
    cargo run -p lapwing-sitl-xplane --example capture-state-xplane -- {{ARGS}}

# Joystick flight (as fly-manual) recording raw RealFlight state to CSV, e.g. `just capture --output roll.csv`
capture *ARGS:
    cargo run -p lapwing-sitl-realflight --example capture-state-realflight -- {{ARGS}}

# Renders a waypoint script as a 3D flight path, e.g. `just plot flights/figure_eight.csv out.svg`
plot *ARGS:
    cargo run --bin plot_flight -- {{ARGS}}

# (Re)writes flights/figure_eight.csv; flags such as --half-width resize the path
gen-figure-eight *ARGS:
    cargo run --bin generate_figure_eight -- {{ARGS}}

# Tags a crate release, e.g. `just tag lapwing-sitl 0.1.0` -> lapwing-sitl-v0.1.0
tag CRATE VERSION:
    echo "Tagging repo with {{CRATE}}-v{{VERSION}}"
    git tag {{CRATE}}-v{{VERSION}} -m "{{CRATE}} {{VERSION}}"
    git push origin {{CRATE}}-v{{VERSION}}

# Lists all available versions
versions:
    @git tag
