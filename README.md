# ARNavigation

Navigation drawn on the live view of the road, for iPhone and CarPlay. A blue band as wide as the car lies on the road and shows
the way it would take over the next few seconds: in its lane, behind the car ahead, round the corner the route takes.

**This is a personal experiment.** It only draws. It never steers, brakes or talks to the car, it makes mistakes, and it must not be
relied on while driving. So far it has been tested on recorded drives and in the iPhone simulator, not yet on a phone in a car.

## How it works

All thinking is done on the device. For planning turns the app downloads facts about the junctions on the route, see below.

| Part | What it does |
|---|---|
| comma.ai's driving model (openpilot 1.0, with 0.9.7 as a fallback) | sees the road and proposes a path, ten times a second |
| Apple's DETR segmentation model | outlines vehicles, so the band ends behind them, and finds the car's own hood |
| MapKit | the route: which way to go, never where exactly the road is |
| `LaneBook`, `LaneSense` | the lanes along the whole route, read from aerial photos, and which of them the car is in |
| `SignSpot`, `SignAnchor` | where a turn's sign stands: beside the road just past the turn, picked from photo, map and camera, and then fixed there |
| `LaneMap` | how many lanes the roads at a junction have, which of them turn, and so which one a turn ends in |
| `RoadPicture` | where the car is, to about half a metre: the paint the camera sees is matched with an aerial photo of the junction |
| `GuidanceTracker` | puts it together: the model drives on open road; before a turn the route decides until the model takes the turn itself |
| `RoadRenderer` (Metal) | lays the band and the turn arrows on the road, lit by the video |

### Knowing the lanes before getting there

Along the whole route, a few kilometres ahead of the car, `JunctionData` loads aerial photos and map data, and `LaneBook` reads the lanes
of the road out of them: where they begin on the left, how many there are, and how likely a lane lies at any place across the road.
`LaneSense` finds out which of them the car is in. So a lane change that a turn needs is suggested, and the band moves over, before the
driver does anything. It never leads across a solid line or into oncoming traffic, and waits while a car ahead is in the way. What
comes from behind it cannot see: looking is up to the driver.

### Planning a turn before getting there

For every turn it loads

- an aerial photo from the US government's National Map (USDA/USGS, public domain; mainland US only), and
- the lanes of the roads around it from [OpenStreetMap](https://www.openstreetmap.org/copyright), through public Overpass servers.

With both, the way through the junction is planned as a whole while still approaching: which lane to come out in (a right turn ends in
the rightmost lane, a left turn in the nearest left one), held still on the ground. Without them the app falls back to route and camera.

**Privacy:** both services see which roads you are about to drive, from the beginning of the route to its end, though not who you are. Answers are kept on the phone. "Photos and lanes of the road" in the Demo menu switches it off and deletes them.
The Overpass servers are run by volunteers for light use; an app with many users needs its own.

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

Lane data © OpenStreetMap contributors, [ODbL](https://opendatacommons.org/licenses/odbl/). Aerial photos: USDA/USGS, The National Map.

To [comma.ai](https://comma.ai) for openpilot and comma2k19. This project is not connected with comma.ai, Apple or Tesla.
