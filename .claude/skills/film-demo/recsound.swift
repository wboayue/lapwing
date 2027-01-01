// Records the sound one process plays, and no other, to a WAV file until SIGINT or SIGTERM.
// ScreenCaptureKit doesn't list Parallels' VM process, which plays RealFlight's sound: a Core
// Audio process tap reaches it.
// usage: recsound <pid> <out.wav>
// Exits 0 recorded, 1 failed or with gaps (the sound would drift from the picture), 2 usage.
import AVFoundation
import CoreAudio

func log(_ s: String) { FileHandle.standardError.write((s + "\n").data(using: .utf8)!) }
func check(_ status: OSStatus, _ what: String) {
    if status != noErr { log("\(what) failed: \(status)"); exit(1) }
}
func address(_ selector: AudioObjectPropertySelector) -> AudioObjectPropertyAddress {
    AudioObjectPropertyAddress(mSelector: selector, mScope: kAudioObjectPropertyScopeGlobal, mElement: 0)
}

let args = CommandLine.arguments
guard args.count == 3, var pid = pid_t(args[1]) else { log("usage: recsound <pid> <out.wav>"); exit(2) }

var process = AudioObjectID(0)
var size = UInt32(MemoryLayout<AudioObjectID>.size)
var where_ = address(kAudioHardwarePropertyTranslatePIDToProcessObject)
check(AudioObjectGetPropertyData(AudioObjectID(kAudioObjectSystemObject), &where_,
                                 UInt32(MemoryLayout<pid_t>.size), &pid, &size, &process), "finding the process")
guard process != 0 else { log("process \(pid) has no sound"); exit(1) }

let description = CATapDescription(stereoMixdownOfProcesses: [process])
description.isPrivate = true
description.muteBehavior = .unmuted
var tap = AudioObjectID(0)
check(AudioHardwareCreateProcessTap(description, &tap), "the tap")
var basic = AudioStreamBasicDescription()
size = UInt32(MemoryLayout<AudioStreamBasicDescription>.size)
where_ = address(kAudioTapPropertyFormat)
check(AudioObjectGetPropertyData(tap, &where_, 0, nil, &size, &basic), "the tap's format")
guard let format = AVAudioFormat(streamDescription: &basic) else { log("unknown sound format"); exit(1) }

// A tap is read through an aggregate device holding it. Private: both go when this exits.
var device = AudioObjectID(0)
check(AudioHardwareCreateAggregateDevice([
    kAudioAggregateDeviceNameKey: "film-demo",
    kAudioAggregateDeviceUIDKey: UUID().uuidString,
    kAudioAggregateDeviceIsPrivateKey: true,
    kAudioAggregateDeviceTapAutoStartKey: true,
    kAudioAggregateDeviceTapListKey: [[kAudioSubTapUIDKey: description.uuid.uuidString]],
] as CFDictionary, &device), "the tap's device")

let queue = DispatchQueue(label: "sound")
var file: AVAudioFile?
do {
    file = try AVAudioFile(forWriting: URL(fileURLWithPath: args[2]), settings: [
        AVFormatIDKey: kAudioFormatLinearPCM, AVSampleRateKey: format.sampleRate,
        AVNumberOfChannelsKey: format.channelCount, AVLinearPCMBitDepthKey: 32, AVLinearPCMIsFloatKey: true,
    ], commonFormat: format.commonFormat, interleaved: format.isInterleaved)
} catch { log("can't write \(args[2]): \(error)"); exit(1) }

var first = 0.0, last = 0.0, frames = 0.0
var io: AudioDeviceIOProcID?
check(AudioDeviceCreateIOProcIDWithBlock(&io, device, queue) { _, input, _, _, _ in
    guard let out = file, let buffer = AVAudioPCMBuffer(pcmFormat: format, bufferListNoCopy: input, deallocator: nil),
          buffer.frameLength > 0 else { return }
    let now = Date().timeIntervalSince1970, length = Double(buffer.frameLength) / format.sampleRate
    if first == 0 {
        // The buffer arrives once full: its sound began its own length ago.
        first = now - length
        log("recording from \(first)")
    }
    do { try out.write(from: buffer) } catch { log("can't write: \(error)"); exit(1) }
    last = now
    frames += Double(buffer.frameLength)
}, "reading the tap")
check(AudioDeviceStart(device, io), "starting the tap")

var sources: [DispatchSourceSignal] = []
for sig in [SIGINT, SIGTERM] {
    signal(sig, SIG_IGN)
    let s = DispatchSource.makeSignalSource(signal: sig, queue: queue)
    s.setEventHandler {
        file = nil  // Closes it: the header gets its length.
        guard first > 0 else { log("nothing recorded"); exit(1) }
        let heard = frames / format.sampleRate, lasted = last - first
        log(String(format: "%.1f s of sound in %.1f s", heard, lasted))
        exit(abs(heard - lasted) < 0.25 ? 0 : 1)
    }
    s.resume()
    sources.append(s)
}
dispatchMain()
