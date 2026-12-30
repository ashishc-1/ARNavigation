import Foundation

/// Core ML keeps a compiled copy of every model in the app's caches: some 700 MB for the large one. Every build installed gets
/// new ones, and nobody clears out the old.
enum ModelCache {
    /// Before any model is loaded: a build that runs for the first time throws away what earlier ones left behind.
    static func tidy(_ defaults: UserDefaults = .standard, caches: URL? = FileManager.default.urls(for: .cachesDirectory, in: .userDomainMask).first,
                     bundle: Bundle = .main) {
        let made = (try? bundle.executableURL?.resourceValues(forKeys: [.contentModificationDateKey]))?.contentModificationDate?.timeIntervalSince1970 ?? 0
        let build = "\(bundle.bundlePath) \(Int(made))"
        guard defaults.string(forKey: key) != build else { return }
        if let caches, let name = bundle.bundleIdentifier { try? FileManager.default.removeItem(at: caches.appendingPathComponent(name).appendingPathComponent(folder)) }
        defaults.set(build, forKey: key)
    }
    static let key = "modelsCompiledFor", folder = "com.apple.e5rt.e5bundlecache"
}
