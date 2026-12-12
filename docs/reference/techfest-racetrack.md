# TechFest Autonomous Driving Challenge racetrack reference

Reviewed on 2 December 2026 against the published site and its source at
[`76308e8`][revision]. The site describes how to reproduce a 1:10-scale
arena adapted from the Bosch Future Mobility Challenge (BFMC). It supplies
metric layout drawings for a full arena and a smaller practice track, a
directed graph of the full track, and construction details for markings,
signs and track fixtures. Its source history identifies the site as a local
edition and records the removal of the BFMC vehicle, software, localization
device and some competition-specific instructions. The UAMC rewrite's
[competition brief and open acceptance inputs][acceptance] still govern
UAMC event acceptance. The organizer's confirmation of the course revision,
route and applicable procedures remains an open input. [Site home][home] ·
[Source revision][revision] · [UAMC external dependencies][dependencies]

## What the site covers

| Page | Findings |
| --- | --- |
| [Home][home] | Build the arena in three steps. Lay out the footprint from the vector plans, install and mark the surface, then add signs and fixtures. The annotated overview identifies additional course features. |
| [Arena and Layout][arena] | Footprints, full and test SVGs, the digital graph, the road/highway dimensions, the start target, fixed features and links to printable parts. |
| [Material][material] | Dark roll surface with white paint and four photos showing changes under near-direct illumination. |
| [Road Markings][markings] | Normal and highway lane markings and dimensioned illustrations for a tight curve, crossroads, T-junction, crosswalk, parking, roundabout and start. |
| [Traffic Signs][signs] | Nine sign classes, printable faces, pole and base designs, examples and placement logic. |
| [Other Elements][elements] | Traffic-light placement and indications, pedestrian props, stationary and moving obstacle vehicles, median separators, ramp and tunnel. |

The six authored pages, generated index and search pages were reachable.
The six deployed Sphinx source texts, 13 distinct downloads and 22
distinct embedded technical images matched the reviewed repository byte
for byte. The local figures include those 22 images, the published graph
PNG and a rendered preview of the test SVG. The [upstream license notice][license]
accompanies the figures. The two retail listings were
unavailable during the review, so their current product details and supply
remain unverified. [Source tree][source-tree] · [Deployment workflow][deploy]

## Arena and layouts

| Layout | Published footprint | What the vector shows |
| --- | --- | --- |
| Full race track | **20.65 × 13.80 m**. The SVG declares **20,647.85 × 13,797.95 mm**. | The urban intersection grid, wider highway corridor, roundabout and eastern loop, red lane, crossings, marked start spur and parking. The SVG identifies its underlying drawing as `Track2023.DXF`. [Full SVG][full-svg] |
| Test track | **6.00 × 6.00 m**. Both SVG dimensions are **6,000 mm**. | An outer loop, a dashed S-shaped connection, additional curved markings, a crosswalk and two marked bays on each side of one parking section. The drawing marks a lower-left origin with X right and Y up. The site provides a GraphML for the full arena. [Test SVG][test-svg] |

The footprint describes the drawing and does not include support space
for teams, charging or marshals. SVG dimensions are a better starting
point for scale than screenshot pixels. The painted plan and the
numbered graph are separate inputs. [Arena footprint and CAD files][arena]

![Annotated full arena showing the highway, roundabout, urban grid, parking and start][img-arena]

The annotated plan locates the ramp and highway across the top, the
roundabout and extended loop to the right, the speed curve and tunnel to
the upper left, the traffic-light intersection in the lower-left grid,
and the marked start and parking toward the bottom. The plan also flags
a different lane width, missing markings, a random-start area, fog and
a red bus lane. The SVG shows the red lane and gaps in the paint. The
callouts give useful scene locations, while the site leaves eligibility,
fog settings, lane-use rules and any associated scoring unspecified.
[Published arena overview][arena-image] · [Full SVG][full-svg]

[View the locally rendered test layout][img-test]. The practice vector
is a useful source for track strips and geometry. Its visible features
do not establish a qualification task, start pose or obstacle finish.
[Site test layout][test-svg] · [UAMC qualification design][qualification]

## Road surface and markings

The surface is a dark Black Slate material supplied in **1.6 m-wide
rolls**, with white paint for the markings. Plan seams when laying out
the roll strips. The four reference photographs were taken near direct
sunlight without camera adaptation. Glare increasingly competes with
paint contrast in the shallow-angle sample. The images illustrate
appearance and give no exposure, reflectance, friction or venue-lighting
specification. [Material page][material] · [Supplier reference][supplier]

| Local surface photographs |
| --- |
| [90° sample][img-90] · [65° sample][img-65] · [40° sample][img-40] · [20° sample][img-20] |

| Marking | Normal road | Highway |
| --- | --- | --- |
| Lane width, measured between inner paint edges | About **35 cm** | About **37 cm** |
| White line width | About **2 cm** | **4 cm** |
| Dashed marking | **4.5 cm paint / 4.5 cm gap** | **9 cm paint / 9 cm gap** |
| Drawing | [Normal-road detail][img-road] | [Highway detail][img-highway] |

Continuous markings also occur. The highway CAD screenshot shows example
clear widths of **365.45 mm** and **367.58 mm** and transverse paint
measurements around **38 mm**, consistent with rounded nominal values.
Use the source geometry for a particular feature if it matters to
fitting or scoring. [Arena marking table][arena-markings] ·
[Road Markings page][markings]

### Dimensions carried by the drawings

The following dimensions are labels in the linked drawings. They are
specific to the examples shown. The site describes other junction variants
with broadly similar dimensions. [Road Markings page][markings]

| Feature | Measurements and interpretation | Local drawing |
| --- | --- | --- |
| Tight curve | The site calls this the tightest and most common curve type. The diagram marks **35 cm** of clear lane, offsets of **48, 85 and 122 cm** to the three paint centre lines, and **66.5 and 103.5 cm** to lane centrelines. This is track geometry. Compare the car's swept footprint with it before using it as a maneuver limit. | [Tight curve][img-curve] |
| Four-way and T-junction | Both examples show transverse paint **4 cm** wide, longitudinal paint **2 cm** wide, a **42 cm** transverse dimension and a **25 cm** offset along the approach. Use the drawing to locate the actual extents of the marked approach. | [Four-way junction][img-cross] · [T-junction][img-t] |
| Crosswalk | The example shows **35 cm** stripe span, nominal **3 cm** stripe thickness, a **4 cm** gap between the two dimensioned stripes, and a separate **4 cm** transverse bar with **3.5 cm** clearance from a stripe end. The page applies the marking dimensions to one-lane crossings too. | [Crosswalk][img-zebra] |
| Parallel parking | The bay drawing labels **76.5 × 35 cm** inside the marks and **39 cm** measured across its two **2 cm** paint lines. The dashed side is the lane-facing edge in the drawing. The parking envelope and scoring tolerance depend on the vehicle and event criteria. | [Parking bay][img-park] |
| Roundabout | The drawing labels **90 cm** inside the central circle, **35 cm** clear circulating width on the measured sides, **2 cm** paint and a **168 cm** transverse span on the indicated diagonal. | [Roundabout][img-roundabout] |
| Marked start | The incomplete rectangle is **20 cm** wide. The **56 cm** dimension runs from the closed end of the start outline to the leading edge of the board in the drawing. The site specifies **7 × 6 squares**, each **5 cm** wide, and suggests the board for camera calibration. A complete board of this pattern has **6 × 5 interior corner intersections**. Verify the physical board and pitch before using the target in a calibration profile. | [Marked start and checkerboard][img-start] |

## Digital route graph

The live **Competition_track_graph.graphml** matches the GraphML
currently linked by the original BFMC documentation byte for byte.
The site also publishes a separate numbered figure that overlays node
IDs and directed connections on the track. BFMC describes nodes as
lane-centre samples and `dotted` as a marking attribute distinguishing
dotted from continuous line connections. The BFMC explanation also
describes retaining separate co-located junction nodes to encode
turn connections, including excluding some U-turns. [TechFest GraphML][graphml] ·
[BFMC graph documentation][bfmc-graph] · [BFMC GraphML][bfmc-file]

The inspected graph's SHA-256 is
`4e946838644cece6fc993d156f610e38781b2a67100573b6e21ff7cc62dc4117`.

| Item | Result from the published GraphML |
| --- | --- |
| Topology | **505 nodes**, **556 directed edges**, one weakly connected component. The largest strongly connected component contains **493 nodes**, with **12** singleton components. Directed reachability depends on the start and goal IDs. |
| Node data | Numeric-looking IDs range from **1** to **520** with gaps. Nodes carry `x` and `y` doubles. Bounds are **0.33–20.36 m** in X and **0.32–13.45 m** in Y, inside the vector footprint. |
| Edge data | Edges carry source, target and Boolean `dotted`. There are **167 true** and **389 false** values. The file contains no edge weight, speed restriction, signal association or bay or stop-line identity. |
| Co-located nodes | **480** distinct coordinate pairs for **505** IDs. For example, IDs **57** and **58** both use **(15.48, 3.83)** and have different directed connections. Coordinate-based deduplication can change legal graph reachability. |
| Traffic side | Checked on 2026-12-10: with `y` up, the graph drives **on the right**. In all 286 two-way road pairs checked, the opposite lane is on the driver's left, and roundabout nodes 333–341 run counter-clockwise. AD's modified copy of the graph has `y` flipped. On 2026-12-10 the user read the organiser's "right hand drive" note as keep-left, so Increment 3 reverses the graph ([Increment 3 D10](../wiki/2026-12-10-increment-03-decisions.md#d10-traffic-side-a-course-setting-not-code)). |
| Registration and start | The annotated image shows a lower-left visual origin with X right and Y up. The file has no named start, transform into a ROS frame or control-point data. Establish registration with corresponding surveyed or simulated points and record the transform with the course revision. |

[View the local numbered graph overlay][img-graph]. Use the GraphML as
a routing fixture with directed identity and augment it with stable
lane, movement, stop line, signal, crossing, zone and bay identifiers.
Supply route assignments, rules and maneuver constraints separately.
A marked or `dotted` connection by itself establishes neither passing
permission nor current clearance. The graph provides sparse waypoints,
so a controller still needs continuous, feasible tracking geometry and
a reliable way to associate the car with the intended lane or approach.
[Graph overlay download][graph-png] · [UAMC course interface][course-contract]

## Traffic signs and fixed locations

The site lists **stop, parking, priority, crosswalk, highway entry,
highway exit, roundabout, one-way and no-entry**. The printable PDF has
one **210 × 400 mm** page with all nine faces. Each is sized to fit a
**60 × 60 mm** square. The pole and base place the sign at about
**20 cm** high. The mounting illustration labels **185 ± 5 mm** to
the support top and **205 ± 5 mm** to the installed face top. Its
question-mark placeholder illustrates mounting geometry. Check physical
size after printing because page fitting can rescale the artwork.
[Traffic Signs page][signs] · [Printable sign PDF][sign-pdf] ·
[Face examples][img-sign-cases] · [Mounting drawing][img-sign-build] ·
[Photographed stop sign][img-sign-photo]

The simulator's sign textures are cut from a copy of this PDF
([`uamc_sim/assets/organiser/`](../../ros2_ws/src/uamc_sim/assets/organiser/README.md)). The organiser's
documentation repository carries the MIT licence, which permits the copy; the record is kept beside the file.
Each face is cut at its own ink bounding box and scaled so its longest side fills the 60 mm square, keeping the
aspect ratio (the two highway faces are portrait).

Arena placement is relative to the feature and approach. The site
lists fixed parking signs at the start and end of left and right
parking zones, signals on every entry of the designated intersection,
roundabout signs on every entry, highway signs at entry and exit,
crosswalk signs at every crossing, and a fixed tunnel. It also lists a
separate start light. The site leaves exact sign offsets, facing angles
and approach IDs to course setup. [Arena placement][arena-fixed] ·
[Sign location guidance][sign-location] · [Traffic lights][lights]

## Other elements

| Element | Published details and practical limits |
| --- | --- |
| Traffic lights | **Red, yellow and green**, **24 cm** tall with **4.5 cm** lamps. Five units are described, one at the start and four at the signal-controlled junction. The page mentions a supplementary Wi-Fi UDP indication. It gives no packet format, network setup, source identity, movement mapping, timing or freshness contract. The toy link identifies the housing example. [Signal page][lights] · [Local signal photo][img-light] |
| Pedestrians | The page describes one human-like doll waiting at a marked crossing and another that may cross at an unmarked location depending on the scenario. The photo shows the model on a bicycle. The site gives no movement timing, guaranteed appearance or event trigger. [Pedestrian page][pedestrian] · [Local model photo][img-doll] |
| Obstacle vehicles | Model cars with different casings represent either a stopped or broken-down vehicle or an autonomously moving vehicle. Exact dimensions, motion profiles, separation and passing rules depend on the scenario and organizer. [Obstacle vehicle section][obstacle] |
| Highway separator | Multiple blocks run along the line dividing the two highway directions. The file and rendering describe one part. The page gives no block count, spacing or station range. [Separator section][separator] · [Local block rendering][img-separator] |
| Ramp | Placed before the highway entrance and covered in the same material as the road. The inline image is a perspective rendering with no dimension callouts. The STL provides the underlying shape. [Ramp section][ramp] · [Local ramp rendering][img-ramp] |
| Tunnel | Located on the speed curve. The page links a printable mesh and a SolidWorks drawing and shows a perspective rendering. It publishes no text value for usable clearance or mounting orientation. [Tunnel section][tunnel] · [Local tunnel rendering][img-tunnel] |

### Downloadable fixture models

The dimensions below are axis-aligned X × Y × Z extents measured from
the STL vertices and rounded to two decimal places where useful. STL
coordinates carry no declared unit. Confirm the CAD unit convention,
part orientation and installed clearances before using meshes for
fabrication or Gazebo collision geometry. Shape and collision clearance
can differ from the bounds of a mesh. [Arena model downloads][arena-models]

| Part | STL extents in file units | Source files |
| --- | ---: | --- |
| Ramp | 2,320 × 155 × 860 | [STL][ramp-stl] |
| Tunnel | 1,705.69 × 500 × 2,122.97 | [STL][tunnel-stl] · [SolidWorks drawing][tunnel-drawing] |
| Highway separator | 35 × 156.36 × 70 | [STL][separator-stl] |
| Sign pole | 26.9 × 181 × 11.7 | [STL][pole-stl] · [SolidWorks part][pole-part] |
| Sign base | 50 × 4 × 44.8 | [STL][base-stl] · [SolidWorks part][base-part] |

The site also links the [surface supplier][supplier], a
[TOYANDONA signal listing][signal-product] and a
[Simba EVI Love bicycle doll listing][doll-product]. These are
references for the documented props and material. The supplier link
resolved to a product image during the review. [Material page][material] ·
[Other Elements page][elements]

## Application to the UAMC rewrite

These are candidate practice fixtures tied to the existing increment
plan. Each scored rehearsal needs its own effective scene, measured
criteria, rule inputs and run record. [UAMC verification gates][gates]

| Increment | Useful practice inputs from the site | UAMC evidence still required |
| --- | --- | --- |
| 1. Qualification practice | Use a straight and curve with normal lane widths, realistic paint and a stationary vehicle fixture. The test SVG gives a precedent for curved segments and paint transitions. A local fixture can retain the rewrite's simpler repeatable start. | Record lane keeping, obstacle clearance and standstill. Establish the physical car's geometry, sensing and stopping performance before physical qualification. |
| 2. Basic Navigation Heat | Combine dimensioned junction and crossing patches, printed stop and crossing signs, and a stationary obstruction. Use glare or broken paint to exercise uncertainty at the relevant approach. | Bind a stop line and crossing boundary to the task, and declare static bypass permission, clearance and re-entry conditions. |
| 3. Intermediate Navigation Heat | Exercise a selected route through traffic lights and a roundabout to a measured parking bay. The graph is suitable for testing ambiguous co-located junction IDs. | Bind signals to individual movements and parking to bay identity, occupancy and measured pose. Confirm any organizer-supported signal feed and its association and freshness rules. |
| 4. Semifinal | Use a numbered full-course rehearsal featuring the highway transitions, varying paint, junctions, crossings and parking. Include ramp, tunnel or a reduced-marking segment in a controlled variant if relevant to the chosen course. | Declare course order, speed-zone limits and boundaries, times and restart criteria for that rehearsal. The website gives site geometry for several features but supplies no speed limits or scoring values. |
| 5. Grand Finale | Use moving obstacle vehicles on a combined-course practice scene. Highway transitions, single-lane sections and separated directions provide geometries for testing where to follow, hold or pass under the rehearsal rules. | Establish fresh gap and return-to-lane evidence under the selected rules. Obtain actual passing restrictions and the announced final rule from event officials. |

Before identifying a rehearsal as event-representative, establish which
layout and version the organizer will use, how the model registers to
the actual course, what route and target bay apply, and which markings,
signals and movable elements will be installed. Obtain the actual
start and intervention rules, judging tolerances, crossing and parking
criteria, speed-zone policy and any allowed network interfaces from the
competition authority. Continue to qualify vehicle geometry and cutoff
against the installed hardware through the rewrite's commissioning
process. [UAMC acceptance inputs][acceptance] · [UAMC evidence by environment][evidence]

[home]: https://avishkar-13.github.io/techfest-racetrack-docs/index.html
[arena]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/arena.html
[arena-markings]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/arena.html#markings
[arena-models]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/arena.html#d-printable-track-parts
[arena-fixed]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/arena.html#fixed-positions
[arena-image]: https://avishkar-13.github.io/techfest-racetrack-docs/_images/Track.png
[material]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/material.html
[markings]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/roadmarkings.html
[signs]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/trafficsigns.html
[sign-location]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/trafficsigns.html#location-on-the-track
[elements]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html
[lights]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html#traffic-lights
[pedestrian]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html#pedestrian
[obstacle]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html#obstacle-vehicles
[separator]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html#highway-separator
[ramp]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html#ramp
[tunnel]: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html#tunnel
[full-svg]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/4b38a40db4303b34dc59ef9abcc3b618/Track.svg
[test-svg]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/06a48b67cd910fa747fd47fa79fe8897/Track_Test.svg
[graphml]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/279ac0027eee0e67d8ff53882ee80601/Competition_track_graph.graphml
[graph-png]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/a359ed60f57f65f6d95a1c47ae74d8b2/Competition_track_graph.png
[sign-pdf]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/09e0ff97de6a68afe779c5ccceca3c05/TrafficSign.pdf
[ramp-stl]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/822512271ce6e0f23763b29b7d264d03/ramp.STL
[tunnel-stl]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/4823081dee170aa45e2b4a03469505cf/Tunnel.STL
[tunnel-drawing]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/0c838937dd9d3c7af1a09410391f812f/Tunnel.SLDDRW
[separator-stl]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/d7fd8b0484a41aea011687949a2cc425/Separator_block.STL
[pole-stl]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/9831265f9a73ffa19db234e7340fc89d/SignPole.STL
[pole-part]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/654ce6bef2048e060eded3f8274cc533/SignPole.SLDPRT
[base-stl]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/77a8f7923a3b3567f3f3b99903eff362/SignPole_Base.STL
[base-part]: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/d46f2021439da474373d401b5778fd19/SignPole_Base.SLDPRT
[supplier]: https://www.poolsidebycgt.com/north-america/black-slate-2/
[signal-product]: https://www.amazon.com/dp/B08SM96CHK
[doll-product]: https://www.amazon.co.uk/dp/B000UTKNI0
[revision]: https://github.com/Avishkar-13/techfest-racetrack-docs/commit/76308e8215fd1c4273b034ee4de10dda0bb79f15
[source-tree]: https://github.com/Avishkar-13/techfest-racetrack-docs/tree/76308e8215fd1c4273b034ee4de10dda0bb79f15/source
[deploy]: https://github.com/Avishkar-13/techfest-racetrack-docs/blob/76308e8215fd1c4273b034ee4de10dda0bb79f15/.github/workflows/docs-deploy.yml
[bfmc-graph]: https://documentation.boschfuturemobility.com/data/vehicletoeverything/TrafficCommunication.html#mapping-of-the-track
[bfmc-file]: https://github.com/ECC-BFMC/Documentation/blob/master/source/racetrack/Competition_track_graph.graphml
[dependencies]: ../design/README.md#external-dependencies
[qualification]: ../guides/practice-simulation.md#first-working-simulation
[course-contract]: ../design/interface-control.md#if-course
[acceptance]: ../design/system-requirements.md#acceptance-values-and-open-inputs
[gates]: ../design/verification-validation.md#scenario-validation-and-increment-gates
[evidence]: ../design/verification-validation.md#evidence-by-environment
[license]: techfest-racetrack-images/LICENSE
[img-arena]: techfest-racetrack-images/Track.png
[img-test]: techfest-racetrack-images/Track_Test.png
[img-graph]: techfest-racetrack-images/Competition_track_graph.png
[img-90]: techfest-racetrack-images/Piece90deg.jpeg
[img-65]: techfest-racetrack-images/Piece65deg.jpeg
[img-40]: techfest-racetrack-images/Piece40deg.jpeg
[img-20]: techfest-racetrack-images/Piece20deg.jpeg
[img-road]: techfest-racetrack-images/road.png
[img-highway]: techfest-racetrack-images/Highway.png
[img-curve]: techfest-racetrack-images/marking_tight_curve.png
[img-cross]: techfest-racetrack-images/intersection.png
[img-t]: techfest-racetrack-images/intersection_T.png
[img-zebra]: techfest-racetrack-images/Crosswalk.PNG
[img-park]: techfest-racetrack-images/Parking_spots.PNG
[img-roundabout]: techfest-racetrack-images/Roundabout.PNG
[img-start]: techfest-racetrack-images/Start.PNG
[img-sign-cases]: techfest-racetrack-images/TrafficSign_Example.png
[img-sign-build]: techfest-racetrack-images/TrafficSign_Construct.png
[img-sign-photo]: techfest-racetrack-images/StopSignReal.jpg
[img-light]: techfest-racetrack-images/TrafficLight.jpg
[img-doll]: techfest-racetrack-images/Pedestriandoll.png
[img-separator]: techfest-racetrack-images/HighwaySeparator.png
[img-ramp]: techfest-racetrack-images/ramp.png
[img-tunnel]: techfest-racetrack-images/tunnel.png
