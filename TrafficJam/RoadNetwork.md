# Road network

Open [the city demo](Assets/Scenes/SimplePoly%20City%20-%20Low%20Poly%20Assets_Demo%20Scene.unity) in Unity. **Traffic Roads** covers the imported grid from X −60 to 300 and Z −30 to 300. Sixteen junctions have independent signals. Three streets continue beyond the northern edge. The main scene holds the city meshes. Its SubScene holds the paths, signal markers and building access points. Move the meshes and their paths together.

## Drive the demo

Press **Play**. The camera frames the original block. The demo opens with a target of 144 active cars spread across the street grid. It checks for departures every 0.25 seconds with a cap of 160 driving vehicles. The boundary fleet includes 21 vehicle models. Local and circuit trips favor compact cars. Cars leave at an outer exit or park at a curb.

Use the **Speed** slider for 0–5× simulation time. **Pause** and **Resume** preserve the last nonzero speed. **1x** returns to normal. **Fly camera** looks north along the street toward the intersection at X 120, Z 60. Hold the right mouse button and move the mouse to look around. Use **WASD** to move, **Q / E** to descend or climb and **Shift** to boost. Flight works while paused. **Map view** returns to the original orthographic framing.

Left-click a vehicle or pedestrian in either view to inspect it, even while paused. A mint marker indicates the selection. Click empty space, press **Esc** outside mouse look or use **X** to dismiss. The panel reads the current activity, speed or walking leg and the resident's GOAP plan. For example, a hungry resident without meal funds can have a factory stop followed by a meal. The first stop is the actual journey or visit. Any following step is a preview from the shared policy and may change if a trip fails. Need values range from 0 to 255. The white tick marks 100, when a need becomes eligible for planning. Ambient traffic has no resident plan.

On **Traffic Roads → Road Network → Traffic Spawner Authoring**, **Distributed Target** fills reachable straight lanes at startup and replenishes empty ones below target. **Max Vehicles** caps active cars, leaving room above the target for passenger bookings. Set the target to zero to generate vehicles only from entrances and bookings.

**Local Parking** gives neighborhood traffic its own curb spaces on the supplied 30 m streets. It excludes entrances, exits and building pickup lanes. Each departing car tries to reserve one reachable space. If it cannot, it uses a reachable boundary exit. The spawner interleaves one boundary departure after eight interior departures with local parking, or two without it. Blocked interior starts can give their turn to the boundary queue. Resident bookings bypass this limit.

The first circuit starts from the northwest approach, joins the block at (90, 60), turns right at (120, 60), (120, −30), (30, −30) and (30, 60), then moves to the inner lane and turns left toward the north exit at X 120. **Loop Every** is 1, so each ambient departure from this approach takes the circuit. Set it to 0 to disable demonstration laps.

Edit **Traffic Roads → Road Network → Traffic Spawner Authoring** to change demand, the fleet, vehicle dynamics and signal durations. New models should have **Car Authoring**, a root MeshFilter, unit scale and local +Z forward. The baker measures the length and width around the pivot.

### Approaches and signals

**Five Lane** on **Road Network Authoring** bakes two through lanes per direction and one centre strip. The inner lane goes straight. The curb lane can go straight or turn right. Where a street ends at a T, the inner lane feeds the left pocket and the curb lane turns right. The centre stays empty between the 42 left-turn pockets. On single-tile blocks, opposing pockets use the last 15 m at each end, including a 9 m taper. Longer blocks use 24 m pockets with a 15 m taper. Yellow hatching marks unused centre space. On the original 20 m layout, **Turn Pockets** alone still supports a single through lane per direction.

Drivers use 94 baked lane-change paths between junctions. Before taking a planned crossover, a driver checks both lanes for room and reserves them until the rear clears. The reservation follows the rear bumper with 1 m of extra room. Following traffic can use the remaining space even if the leader stops. Once the first driver enters, the parallel lane can start moving. Drivers approaching a shared merge must establish a front-to-back gap before the last 12 m of the junction. They keep checking both lanes as they approach the merge and while changing lanes. The left pocket and inner lane share a queue until they separate. Pickups and parking stay at the curb. Vehicle models fit within 2.45 m by 6.6 m on this layout. Compact cars still use the tighter parking limits. **Traffic Street Surface** draws the centre markings, dashed dividers and legal arrows from the streamed graph. The markings appear in Play Mode.

The colored stop lines show each junction's signal. Each **Intersection Authoring** lets you offset its first north–south green. The demo alternates directions with 17 seconds green, 2 seconds yellow and 1 second all-red. Cars that have entered can finish after the signal changes.

On five-lane roads a left turn can start on yellow if its nose can cross in time, including a stopped driver at the line with at least 0.6 seconds left. Through and curb traffic need an existing grant and must be within braking distance with a short reaction allowance. An unimpeded driver accelerates 25% harder on yellow up to the normal speed limit. Entry and exit crosswalks, conflicting vehicles and space on the far side still matter. A staged left can use a gap before a distant oncoming car reserves the junction, or finish as soon as the rear of an opposing through car is clear of the entire turn.

On green, a queue can follow its leader through the same straight path as long as the exit has room for the whole group. A green right turn has no mandatory stop. A driver can follow a straight leader once its rear clears the corner or another right turn once it moves past the yield point. A stopped driver yielding in the bend still holds the queue. Up to seven compatible vehicles can hold permission at one junction. A driver turning left can pull forward with wheels straight while yielding to oncoming traffic. Opposing left and right turns can finish together into distinct inner and curb lanes. A planned merge still requires a gap behind the opposing car. A driver turning right can approach the far crosswalk while pedestrians cross. Vehicles longer than 5.2 m pull up 5.9 m along the bend and keep the entry crossing closed until they clear it. A waiting car releases the crosswalk behind it once its rear clears. These distances assume the demo's 30 m tiles and right-hand traffic.

A through driver can pass a slow right turn or stopped queue from the curb lane, even starting from rest. A vehicle up to 5.2 m long needs 7 m of forward travel to change lanes. Longer vehicles need 10 m. Drivers check the inner lane and its turn pocket for front and rear clearance and verify that the new route still reaches the planned destination. Both lanes stay reserved while the driver changes lanes. The car moves sideways only as it travels forward. To prevent weaving, the city allows one such pass per trip and keeps dedicated circuit drivers on their route.

## Resident goals and trips

Press **Play** and open **Window → Traffic → Resident Trips**. Pick a resident to see their goal, meal funds, location, trip ID and needs. Watch a hungry resident without meal funds. They must reach a factory and finish working, then reach a food source and finish eating. A resident already at the required place starts the activity there. Time spent waiting for a car or driving does not satisfy a need.

The demo has 48 residents. Every three simulated seconds, hunger rises by five, fatigue by four and boredom by three. At 100 the most urgent need becomes the goal. The resident keeps that goal through prerequisite activities. Each visit takes three seconds. A travelling resident appears as a capsule on foot and as a passenger during a car trip. Another 106 pedestrians circulate in the background.

| Place | Road tile centers (X, Z) | Effect on completion |
|---|---|---|
| House | (180, 60), (90, 210), (240, 210), (30, 30) | Clear fatigue |
| Factory | (270, −30) | Earn one meal payment |
| Grocery store | (0, 150) | Spend the payment and clear hunger |
| Restaurant | (−60, 0), (90, 150), (150, −30) | Spend the payment and clear hunger |
| Stadium | (210, 90) | Clear boredom |

**Traffic Roads → Road Network → Resident Authoring** controls the population, timing and places. Assign 4–16 distinct road tiles, with all four effects represented and legal car routes in both directions. Pick a two-way straight beside each building and drag the building from the saved main scene into **Building**. The doorway is a projection of its position onto the sidewalk. The midpoint on that side serves as pickup and parking. Set **Curb Road** to a reachable stop when the original curb has restricted access. The house at (90, 210) uses the stop at (150, 210) across the intersection. Residents walk between the door and stop. For a destination outside the map, leave **Building** empty and choose a boundary tile with one entrance and one exit.

The editor stores the building's global ID and position so the SubScene can bake independently. After moving buildings, open both scenes for editing, run **Tools → Traffic → Refresh Building Connections**, check any unresolved links and save the SubScene. Reassign the road if a building has moved to a different street. Disable **Resident Authoring** to run ambient traffic on its own.

The GOAP search considers place, payment, action preconditions and effects. It minimizes travel and activity time. Trips of up to 187.5 m by sidewalk use a direct walk. Other trips use estimated driving time, the walks to and from the curb and a configurable 20-second pickup allowance. Each building has one parking bay. The dispatcher reserves it at departure. A car shifts sideways into the bay on arrival and retires eight seconds later. The parking maneuver is instantaneous.

The baker saves one byte per combination of starting place, payment and goal, 60 bytes in this demo. Live queues affect driving routes and arrival times. The activity policy is shared until rebaked. Standalone domains without this table use a search in the parallel resident job.

`ResidentSystem` runs about four times per simulated second. Its two components use 12 bytes for the resident and three for the journey, before ECS bookkeeping. The city adds an eight-byte walking request. A different transport adapter can consume `ResidentJourney` requests, set them to `InTransit`, then report `Arrived` or `Failed`. Failed trips preserve location, funds and goal. On the next need tick the resident looks for another useful destination, retrying the original plan if necessary.

## Pedestrians and red turns

The cyan capsules follow a separate sidewalk graph. Each junction tracks the crosswalk on each arm independently. People walking north–south can cross the east and west arms during north–south green. People walking east–west can cross the north and south arms during east–west green. A driver turning on green checks the entry crossing, gives new WALK requests priority and can finish as soon as everyone has cleared the intended exit lane. A right turn can continue if an approaching pedestrian is more than 4.5 seconds from the conflict area at the start of the bend or more than 3.5 seconds away after 5.8 m of travel. This assumes the demo movement model and requires adequate acceleration, braking and room to clear the crossing, including both lanes for a planned merge. A vehicle already over the stop line clears before its crosswalk reopens. The demo opens WALK for the first 6 seconds of parallel green. Walkers check their pace and the remaining crossing time before stepping out. People already crossing can finish, even if the light changes. On the five-lane roads, a straight driver checks both the entry and exit lanes. A lane opens only once every pedestrian on that crossing has passed it with clearance. Missing lane or crossing information keeps the crossing protected.

With **Allow Right On Red** enabled in **Traffic Spawner Authoring**, a right-turning driver must stop within 5 cm of the line for 0.75 seconds during the other direction's green. A turn requires space beyond the junction and yields to green traffic and pedestrians on either conflicting arm. The controller rechecks the exit and priority until the bumper enters. Once the turn is committed, a green through car or right turn on the five-lane layout can use an independent path. The turn keeps its original permission and conflicting movements wait for it to clear. No red turn starts during yellow or all-red clearance.

On **Road Network**, **Pedestrian Authoring** sets the capsule prefab, speed, pivot height and number of walkers per path. The supplied capsule is 0.7 m wide and 1.9 m high. The demo places two walkers per circuit. Disable this component to use just the vehicle simulation.

The baker derives paired tracks 12.25 m and 13.71 m from the center of the supplied straight streets. Short corner links connect sidewalks and crossings, including continuous sidewalks along the closed side of a T-junction. Ambient walkers turn back at outer approaches. Resident walks use cached directed routes. The service can also route arbitrary points. A spatial grid checks nearby capsules' proposed movement and holds queues back from busy corners. Heavy demand can take several signal cycles to clear. Curves, slopes and other sidewalk layouts need their own geometry.

The dispatcher groups cached walks by the actual sidewalk starting point. It checks available space once per origin and admits the oldest request first, breaking ties by entity index. The shared table stores the paths, so only active walkers need route buffers. For a standalone point-to-point walk, give an entity `WalkEndpoints` with the two world positions and a `WalkRequest` set to `Pending`. Monitor that request for `Arrived` or `Failed`. No resident or car component is required.

## Inspect and extend

1. Open **Traffic Roads** for editing in the Hierarchy. Select its **Road Network** root, frame it in Scene view, and enable Gizmos. The inspector displays the same graph the baker builds. Arrows show permitted travel. Blue discs mark entrances with no incoming lane. Orange discs mark exits with no successor.
2. Drag **Two Way Straight**, **Three Way Junction** or **Four Way Junction** from [Assets/Traffic](Assets/Traffic) under the network root. Align the new instance with the corresponding mesh in world space. Local north is +Z and the three-way template has no southern arm. Templates use 20 m local spacing. Both **City Layout** and **Road Network** are scaled 1.5× in X and Z about (120, 60), giving 30 m world spacing. Five-lane baking places lane centres 3.25 m and 6.5 m from the centreline.
3. For a custom piece, add **Road Authoring** and create one ordered path per allowed movement. **From** and **to** are the local boundary sides. For example, a straight lane moving along +Z enters at South and leaves at North. Several movements can share an entrance. The four-way template includes straight, left and right from each approach. It has no U-turns.
4. Keep the first and last segments aligned with their boundary sides. Matching uses 3D distance (5 cm by default), opposing boundary directions and compatible travel tangents. Connect roads by placing their nodes together. A gap leaves open ends. Two different destination tiles matching one exit cause a validation error.
5. **Loop Start** points to the straight at (90, 60), with **Loop Direction** set to East. The baker traces four right turns back to that lane, then finds reachable feeders. Clear the reference for a layout without a circuit.
6. Select **Road Network** and click **Validate road network**. With **Five Lane** enabled, expect 84 roads, 565 directed paths, 794 links, 8,602 samples, a 12-lane circuit and six open ends in each direction. Check that open ends occur only at the outside edges. Save the SubScene.

The old two-path prototype on the city mesh `Road Lane_01 (9)` is disabled and preserved for reference. Edit the SubScene instance instead. The saved city test fixture checks the initial layout, so update its expected counts when you extend the network.

## Read the baked graph

Each enabled `RoadNetworkAuthoring` root bakes its active child roads into one `RoadNetwork` component. For a single loaded network, an ECS system can use the following pattern inside `OnUpdate`. Gate the system with `state.RequireForUpdate<RoadNetwork>()` in `OnCreate` while the SubScene streams in.

```csharp
var network = SystemAPI.GetSingleton<RoadNetwork>();
ref var graph = ref network.Graph.Value;
var lane = graph.Lanes[laneId];
var road = graph.Roads[lane.RoadIndex];
for (int i = 0; i < lane.SuccessorCount; ++i)
{
    int nextLaneId = graph.Successors[lane.FirstSuccessor + i];
    // Evaluate this legal movement.
}
```

Pass the blob reference to read-only jobs. Do not dispose a scene-owned blob or retain it past scene unload. Lane and road IDs are indices valid for that bake. Rebuild cached routes if the graph changes. Use `graph.IsPocket(id)` to identify left-only approaches and `graph.Sibling(id)` for their adjacent lane, or −1 when there is no fork. Each lane uses a contiguous range starting at `FirstSample` with `SampleCount` samples. Positions are world space and distance is cumulative in metres. Speed limits are km/h. The byte key stores world cardinal sides and is not a unique lane ID. The graph contains topology and geometry. Dynamic signal phases and vehicle occupancy belong in separate runtime data.

## How a trip runs

The fixed-step `TrafficSimulationGroup` keeps the following stages separate.

1. `RoadJourneySystem` translates place IDs into walking requests and vehicle orders. `WalkServiceSystem` dispatches a capsule once there is room at the door. The capsule follows a key into the shared walk table. Only custom point-to-point walks need private step buffers. Each vehicle pickup has a FIFO queue. `VehicleSpawnSystem` checks entry space and parking availability before taking an order. It also supplies ambient traffic and scheduled laps.
2. `VehicleRoutingSystem` searches directed lanes in parallel across chunks and reuses scratch memory within a chunk. `NeedsVehicleRoute` marks initial requests. Networks without forks follow the only possible path and skip congestion sampling. On branching networks a parallel snapshot estimates queue delays per lane every quarter second. One of four staggered groups can reconsider its route at a safe approach. A replacement must save both two seconds and 15% of expected time. Circuit trips, granted crossings and active lane changes are protected. Route buffers contain four full-width inline lane indices and grow for longer journeys.
3. `VehicleLaneChangeSystem` checks passing opportunities at most every 125 ms on five-lane roads. A parallel snapshot includes approaching traffic across tile boundaries and right turns waiting inside the junction. Drivers check gaps and propose changes in parallel. The lowest eligible trip ID wins a contested tile. Custom roads with lateral links retain the 1.5-second sweep. `VehicleTrafficSystem` tracks active changes on every fixed step. Each `JunctionSignal` resolves its own approaches using a bounded list of permissions. A second visit needs fresh permission. Parallel jobs compute a target speed and hard distance limit per car.
4. `KinematicMovementSystem` proposes speed and distance. To substitute another model, disable this system and run a single replacement in `VehicleMovementGroup`. Read `VehicleState` and `VehicleMotionLimit` and write `VehicleMotion` every fixed tick. A positive `AccelerationOverride` requests acceleration in m/s². Zero uses the provider's normal acceleration. Only `VehicleProgressSystem` commits motion, follows lane samples, validates transitions and writes the pose. Missing proposals leave the car stopped.
5. After progress, `RoadJourneySystem` checks the trip against the original request and dispatches any remaining walk from the parking bay. The resident begins the activity only after reaching the destination. `VehicleRetirementSystem` retires outer trips immediately and keeps parked vehicles visible until their bays are released.

## Scaling the simulation

The simulation uses Burst jobs across ECS chunks. Small batches use a single worker where parallel dispatch would create many tiny tasks. At 64 cars or fewer, one pass gathers lane occupancy and junction candidates. Larger fleets filter approach queues in parallel before signals resolve them. Pedestrian movement switches to parallel chunks at 512 walkers. A single writer owns departure order, trip IDs, the vehicle cap and queue heads. Initial pedestrian placement and same-door spawn reservations also have a single writer. Structural changes play back through Unity's command buffers.

The baker stores speed and straight-axis metadata in the existing 24-byte lane record. The spawner adds 8 bytes of lane-change state per vehicle on five-lane graphs or graphs with lateral links. A cached walker stores its route key and the walk table's ECS change version. Treat a published table as immutable. Replacing or writing the cache invalidates active cached walks, which report failure for replanning. Keep the walking service and vehicle retirement systems active through despawn so they can remove the cleanup components, release bays and close outstanding trips. The journey adapter clears queued rides if its road graph unloads.

The traffic snapshot uses one 32-bit key per lane and 32 m interval. The final interval collects everything beyond 4,064 m, or earlier if a very large graph needs more key space for lane IDs. Maintain `TrafficSettings.VehicleLength` at least as long as the largest car, including both overhangs, so the lookup can safely skip more distant vehicles. The baker calculates this bound from the fleet. Assign each stop-line renderer to exactly one signal to keep parallel color writes independent.

## Measure simulation cost

On Windows run `.\MeasureTraffic.ps1 -CheckOnly` from the project directory. The launcher skips timing when another Editor is open or CPU usage exceeds 10% during the five-second preflight. Start a quiet run with `.\MeasureTraffic.ps1 -Label trial1`. It rejects missing results and more than 10% average CPU use outside the benchmark process during either measured suite. These thresholds help screen interference. Avoid concurrent builds and profiling sessions even when the check passes.

The launcher invokes `unity run . -- -nographics -executeMethod TrafficCityBenchmark.Run`. Both workloads discard a warm-up run and then measure seven fresh ECS worlds at 50 ms simulation steps. The logs include workload checks, raw tick times, medians and 95th percentiles. Timings include job completion and allocator reset. They exclude setup, validation and rendering.

- The synthetic run uses 4,096 cars, 4,096 residents and 128 signalized intersections for 180 ticks. It includes initial routing, signals, following, movement, GOAP and simulated transfers.
- The city run builds the graphs from the saved Traffic Roads scene and uses the authored fleet, 2,048 residents, pedestrians, parking, booking and command buffer playback. Each world warms up for 300 ticks before 1,800 measured ticks.

Interleave baseline and candidate runs with identical benchmark sources, Editor, worker count and Burst settings. Check that the workload counters agree before comparing medians and tails. Measure a representative Player separately for frame rates. Close **Resident Trips** during interactive profiling because its inspection can cause jobs to complete early.

## Verify

From the Unity project directory with the Editor closed, run `unity test . --mode EditMode --output Logs/TrafficTests.xml`. Use a graphics-capable Editor for the city's URP renderer.

- The city test enters Play Mode and checks the saved graph, fleet, signal colors, entry permissions, queue spacing, concurrent crossings and completed loops over five simulated minutes. It checks for overlapping vehicle rectangles at 125 ms intervals and requires traffic to reach exits every minute. The log reports completed passes and stopped samples on green within 15 m of the line. A car waiting through several samples contributes to each one. `CITY RIGHTS` reports right-turn approach stops, reasons for denied entry and stops within the bend separately. `CITY HOLDS` separates the reasons recorded for ungranted through queue heads from the subset within 5 cm of the line. A head farther back may still be waiting behind a shared turn pocket or changing lanes. The test rejects an unexplained hold at the line. `CITY PATHS` counts staggered through pairs inside the junction before a merge and walkers past reserved lanes.
- The same run checks all 53 crosswalk arms. It requires pedestrians to wait and finish crossing at all 16 junctions, observes walkers moving alongside straight-through traffic on a shared green and requires at least one driver to turn right on red. It verifies that drivers have used independent exit lanes simultaneously and that walkers sharing a crossing with a turn stay clear of the turning path. Every 125 ms it checks walk signals, vehicle permissions, capsule spacing, parked vehicle clearance and rendered footprints.
- The city check also samples the opening camera throughout the run, counts completed local parking trips separately from resident journeys, and uses uGUI raycasts and pointer events to exercise the slider and buttons. It selects a resident driver, an ambient car and a pedestrian using their screen positions. Append `-- -trafficCaptureViews` to the test command to save offscreen captures of the map, fly camera and inspector under `Logs`.
- The fleet job test runs 4,096 entities across 128 synthetic straight lanes. It checks route requests, gap limits, acceleration and the behavior when no movement provider runs on the next step. It does not measure rendering cost or city throughput.
- All 90 directed building pairs must be connected on foot. The test tracks bookings, arrivals, direct walks and car transfers, exclusive bay use and all three need effects. It requires a complete work and meal sequence. A separate 4,096-resident test runs the planner without roads or vehicles.
- The final 90 simulated seconds raise the population to 2,048 in the loaded city. The test checks that new residents complete trips despite queues, while monitoring car and pedestrian spacing. The street network and vehicle cap stay the same. Check the `RUSH` log for active cars, walkers and waiting residents.

On Unity 6000.7.0f1 a batch run that enters Play Mode may report two open preview scenes during shutdown. An Editor shutdown probe identified both as Entities companion scenes (`CompanionScene` and `CompanionSceneLiveConversion`). The package registers their cleanup on assembly reload. Leave their lifetime to Entities. Investigate other leak reports independently.
