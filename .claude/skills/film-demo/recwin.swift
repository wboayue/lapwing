// Records one window, without the cursor or sound, to an H.264 movie until SIGINT or SIGTERM, or
// for a time. It follows the window when it moves; resized, the window no longer fills the picture.
// usage: recwin <owner app name> <window title> <out.mp4> [seconds]
import AppKit
import AVFoundation
import ScreenCaptureKit

func log(_ s: String) { FileHandle.standardError.write((s + "\n").data(using: .utf8)!) }

let args = CommandLine.arguments
guard args.count >= 4 else { log("usage: recwin <app> <title> <out.mp4> [seconds]"); exit(2) }
let app = NSApplication.shared
app.setActivationPolicy(.accessory)

final class Recorder: NSObject, SCStreamDelegate, SCStreamOutput {
    let queue = DispatchQueue(label: "frames")
    var writer: AVAssetWriter!
    var input: AVAssetWriterInput!
    var stream: SCStream!
    var frames = 0, dropped = 0
    var stopping = false
    var follower: Timer?

    func start() async throws {
        let content = try await SCShareableContent.excludingDesktopWindows(true, onScreenWindowsOnly: true)
        let found = content.windows.filter {
            ($0.owningApplication?.applicationName ?? "").contains(args[1]) && ($0.title ?? "") == args[2]
        }
        guard let window = found.max(by: { $0.frame.width < $1.frame.width }) else {
            log("no such window"); exit(3)
        }
        guard let display = content.displays.first(where: { $0.frame.intersects(window.frame) }) else {
            log("no display"); exit(3)
        }
        // Only this window is drawn: whatever covers it, notifications included, is left out.
        let filter = SCContentFilter(display: display, including: [window])
        let scale = CGFloat(filter.pointPixelScale)
        let config = SCStreamConfiguration()
        config.width = Int(window.frame.width * scale) / 2 * 2
        config.height = Int(window.frame.height * scale) / 2 * 2
        config.minimumFrameInterval = CMTime(value: 1, timescale: 60)
        config.sourceRect = window.frame.offsetBy(dx: -display.frame.minX, dy: -display.frame.minY)
        config.showsCursor = false
        config.queueDepth = 8
        config.pixelFormat = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange
        writer = try AVAssetWriter(outputURL: URL(fileURLWithPath: args[3]), fileType: .mp4)
        input = AVAssetWriterInput(mediaType: .video, outputSettings: [
            AVVideoCodecKey: AVVideoCodecType.h264,
            AVVideoWidthKey: config.width,
            AVVideoHeightKey: config.height,
            AVVideoCompressionPropertiesKey: [
                AVVideoAverageBitRateKey: 40_000_000,
                AVVideoExpectedSourceFrameRateKey: 60,
            ],
        ])
        input.expectsMediaDataInRealTime = true
        writer.add(input)
        log("window \(window.frame) at \(config.width)x\(config.height)")
        stream = SCStream(filter: filter, configuration: config, delegate: self)
        try stream.addStreamOutput(self, type: .screen, sampleHandlerQueue: queue)
        try await stream.startCapture()
        await MainActor.run { follow(window.windowID, from: window.frame, on: display.frame, config) }
    }

    /// Keeps the picture on the window: the stream films a place on the display, not the window.
    func follow(_ id: CGWindowID, from start: CGRect, on display: CGRect, _ config: SCStreamConfiguration) {
        var frame = start
        follower = Timer.scheduledTimer(withTimeInterval: 0.25, repeats: true) { _ in
            guard let list = CGWindowListCopyWindowInfo(.optionIncludingWindow, id) as? [[String: Any]],
                  let bounds = list.first?[kCGWindowBounds as String] as? NSDictionary,
                  let now = CGRect(dictionaryRepresentation: bounds), now != frame else { return }
            log(now.size == frame.size ? "window moved to \(now.origin)" : "window resized to \(now.size)")
            frame = now
            config.sourceRect = now.offsetBy(dx: -display.minX, dy: -display.minY)
            self.stream.updateConfiguration(config) { if let e = $0 { log("can't follow the window: \(e)") } }
        }
    }

    func stream(_ s: SCStream, didOutputSampleBuffer b: CMSampleBuffer, of type: SCStreamOutputType) {
        // Idle and blank frames carry no picture.
        guard !stopping, type == .screen, b.isValid, b.imageBuffer != nil,
              let info = CMSampleBufferGetSampleAttachmentsArray(b, createIfNecessary: false)
                as? [[SCStreamFrameInfo: Any]],
              let raw = info.first?[.status] as? Int, SCFrameStatus(rawValue: raw) == .complete
        else { return }
        if writer.status == .unknown {
            guard writer.startWriting() else { log("writer: \(writer.error!)"); exit(1) }
            writer.startSession(atSourceTime: b.presentationTimeStamp)
            log("recording from \(Date().timeIntervalSince1970)")
        }
        if input.isReadyForMoreMediaData, input.append(b) { frames += 1 } else { dropped += 1 }
        if writer.status == .failed { log("writer: \(writer.error!)"); exit(1) }
    }

    func stream(_ s: SCStream, didStopWithError error: Error) { log("stopped: \(error)"); finish() }

    func finish() {
        queue.async {
            if self.stopping { return }
            self.stopping = true
            guard self.writer.status == .writing else { log("nothing recorded"); exit(1) }
            self.input.markAsFinished()
            self.writer.finishWriting {
                log("\(self.frames) frames, \(self.dropped) dropped")
                exit(self.writer.status == .completed ? 0 : 1)
            }
        }
    }
}

let recorder = Recorder()
var sources: [DispatchSourceSignal] = []
for sig in [SIGINT, SIGTERM] {
    signal(sig, SIG_IGN)
    let s = DispatchSource.makeSignalSource(signal: sig, queue: .main)
    s.setEventHandler { recorder.finish() }
    s.resume()
    sources.append(s)
}
if args.count > 4, let seconds = Double(args[4]) {
    DispatchQueue.main.asyncAfter(deadline: .now() + seconds) { recorder.finish() }
}
Task {
    do { try await recorder.start() } catch { log("can't record: \(error)"); exit(1) }
}
app.run()
