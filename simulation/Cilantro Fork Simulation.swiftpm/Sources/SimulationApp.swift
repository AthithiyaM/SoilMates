import SwiftUI
import WebKit

@main
struct SimulationApp: App {
    var body: some Scene {
        WindowGroup {
            SimulationView()
        }
    }
}

private struct SimulationView: UIViewRepresentable {
    func makeUIView(context: Context) -> WKWebView {
        let configuration = WKWebViewConfiguration()
        configuration.defaultWebpagePreferences.allowsContentJavaScript = true

        let webView = WKWebView(frame: .zero, configuration: configuration)
        webView.scrollView.contentInsetAdjustmentBehavior = .never
        webView.scrollView.alwaysBounceHorizontal = false
        webView.scrollView.bouncesZoom = false

        do {
            let file = try EmbeddedSimulation.writeLocalFile()
            webView.loadFileURL(file, allowingReadAccessTo: file)
        } catch {
            webView.loadHTMLString("""
                <!doctype html>
                <html lang="en">
                <meta name="viewport" content="width=device-width, initial-scale=1">
                <body style="font: 17px system-ui; padding: 24px;">
                <h1>Couldn’t load the simulation</h1>
                <p>Close the app and try running it again.</p>
                </body>
                </html>
                """, baseURL: nil)
        }

        return webView
    }

    func updateUIView(_ webView: WKWebView, context: Context) {}
}
