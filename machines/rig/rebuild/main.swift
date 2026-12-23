// Photos in, mesh + camera poses out, with Apple's PhotogrammetrySession.
// swiftc -O main.swift -o rebuild ; ./rebuild <photo folder> <out folder> [preview|reduced|medium|full|raw] [mask] [high]
import Foundation
import RealityKit

setvbuf(stdout, nil, _IOLBF, 0)
let a = CommandLine.arguments
guard a.count >= 3 else { print("rebuild <photos> <out> [detail] [mask] [high]"); exit(2) }
let input = URL(fileURLWithPath: a[1]), out = URL(fileURLWithPath: a[2])
let level: [String: PhotogrammetrySession.Request.Detail] = ["preview": .preview, "reduced": .reduced, "medium": .medium, "full": .full, "raw": .raw]
let detail = a.count > 3 ? level[a[3]]! : .reduced
var c = PhotogrammetrySession.Configuration()
c.isObjectMaskingEnabled = a.contains("mask")
c.featureSensitivity = a.contains("high") ? .high : .normal
c.sampleOrdering = .unordered
let model = out.appendingPathComponent("model", isDirectory: true)      // without the slash Apple refuses the folder
try? FileManager.default.removeItem(at: model)
try FileManager.default.createDirectory(at: model, withIntermediateDirectories: true)
let session = try PhotogrammetrySession(input: input, configuration: c)
try session.process(requests: [.poses, .modelFile(url: model, detail: detail)])
var failed = false
for try await o in session.outputs {
    switch o {
    case .requestComplete(_, let r):
        if case .poses(let p) = r {
            var j: [String: [String: [Float]]] = [:]
            for (id, pose) in p.posesBySample {
                let q = pose.rotation.vector, t = pose.translation
                j[p.urlsBySample[id]?.lastPathComponent ?? "\(id)"] = ["t": [t.x, t.y, t.z], "q_xyzw": [q.x, q.y, q.z, q.w]]
            }
            try JSONSerialization.data(withJSONObject: j, options: [.sortedKeys]).write(to: out.appendingPathComponent("poses.json"))
            print("poses", j.count)
        } else { print("done", r) }
    case .requestError(let r, let e): print("error", r, e); failed = true
    case .invalidSample(let id, let why): print("bad photo", id, why)
    case .skippedSample(let id): print("skipped photo", id)
    case .automaticDownsampling: print("photos were made smaller")
    case .processingCancelled: print("cancelled"); failed = true
    case .processingComplete: print("complete"); exit(failed ? 1 : 0)
    default: break
    }
}
