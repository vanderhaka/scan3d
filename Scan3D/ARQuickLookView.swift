import QuickLook
import SwiftUI
import UIKit

/// Native Apple AR Quick Look sheet that drops the scanned USDZ onto your real desk
/// at exact 1:1 physical print scale (`allowsContentScaling = false`).
struct ARQuickLookView: UIViewControllerRepresentable {
    let url: URL
    let title: String

    func makeCoordinator() -> Coordinator {
        Coordinator(url: url, title: title)
    }

    func makeUIViewController(context: Context) -> UINavigationController {
        let controller = QLPreviewController()
        controller.dataSource = context.coordinator
        let nav = UINavigationController(rootViewController: controller)
        return nav
    }

    func updateUIViewController(_ uiViewController: UINavigationController, context: Context) {}

    final class Coordinator: NSObject, QLPreviewControllerDataSource {
        let url: URL
        let title: String

        init(url: URL, title: String) {
            self.url = url
            self.title = title
        }

        func numberOfPreviewItems(in controller: QLPreviewController) -> Int {
            1
        }

        func previewController(_ controller: QLPreviewController, previewItemAt index: Int) -> any QLPreviewItem {
            #if !targetEnvironment(simulator)
            let item = ARQuickLookPreviewItem(fileAt: url)
            item.allowsContentScaling = false
            item.canonicalWebPageURL = nil
            return item
            #else
            return url as NSURL
            #endif
        }
    }
}
