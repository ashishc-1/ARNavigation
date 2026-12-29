# ARNavigation

Navigation drawn on the live view of the road, for iPhone and CarPlay. A blue band as wide as the car lies on the road and shows
the way it would take over the next few seconds: in its lane, behind the car ahead, round the corner the route takes.

**This is a personal experiment.** It only draws. It never steers, brakes or talks to the car, it makes mistakes, and it must not be
relied on while driving. So far it has been tested on recorded drives and in the iPhone simulator, not yet on a phone in a car.

## How it works

Everything runs on the device.

| Part | What it does |
|---|---|
| comma.ai's driving model (openpilot 1.0, with 0.9.7 as a fallback) | sees the road and proposes a path, ten times a second |
| Apple's DETR segmentation model | outlines vehicles, so the band ends behind them, and finds the car's own hood |
| MapKit | the route: which way to go, never where exactly the road is |
| `GuidanceTracker` | puts it together: the model drives on open road; before a turn the route decides until the model takes the turn itself |
| `RoadRenderer` (Metal) | lays the band, the line and the turn arrows on the road, lit by the video |

The code to start with is [`ARNav/Core/GuidanceTracker.swift`](ARNav/Core/GuidanceTracker.swift).

## Building

Xcode 27, iOS 18 or later. Open `ARNav.xcodeproj` and run the `ARNav` scheme. Tests: `Product > Test`.

- **CarPlay** needs Apple's navigation entitlement (`com.apple.developer.carplay-maps`). Without it the app runs on the phone only.
- The Demo menu plays recorded drives, so it can be tried at a desk.
- The large driving model needs the Neural Engine of a recent iPhone (developed for the iPhone 15 Pro). The simulator uses the small one.

## Models and demo drives

They are too large for git. The app looks for these in `ARNav/Resources/`:

| File | Source | Licence |
|---|---|---|
| `SpringbokEyes.mlpackage`, `SpringbokPlanner.mlpackage` | openpilot 1.0's driving model ([commaai/openpilot_driving_models](https://huggingface.co/commaai/openpilot_driving_models)), split in two and converted to Core ML | MIT |
| `DrivingNet.mlpackage` | `supercombo.onnx` from [openpilot v0.9.7](https://github.com/commaai/openpilot), converted to Core ML | MIT |
| `RoadSegmentation.mlpackage` | [apple/coreml-detr-semantic-segmentation](https://huggingface.co/apple/coreml-detr-semantic-segmentation) (`DETRResnet50SemanticSegmentationF16P8`) | Apache 2.0 |
| `drive-*.mov` | clips from [comma2k19](https://github.com/commaai/comma2k19) | MIT |

A ready-made download of the converted files is planned. Until then the app builds without them but has nothing to see the road with.

## Licence

MIT, see [LICENSE](LICENSE). The models and clips keep their own licences, listed above and in `ARNav/Resources/`.

## Thanks

To [comma.ai](https://comma.ai) for openpilot and comma2k19. This project is not connected with comma.ai, Apple or Tesla.
