# MOTION.md — Robot Motion and Decision Logic

## 1. Project Goal

This document defines the robot motion strategy and decision-making flow for the ROS 2 manipulation simulation.

The robot must:

1. Know the fixed colored floor drop-zone positions at startup.
2. Scan the tabletop to detect all colored boxes.
3. Store each detected box coordinate as a reachable robot arm pose.
4. Visit each stored coordinate one by one.
5. Identify the box color.
6. Pick the box.
7. Move to the matching colored floor position.
8. Drop the box on the correct colored floor tile.

The system is designed for a simulated robot arm using ROS 2, MoveIt 2, Gazebo/RViz, a camera sensor, and color-based object detection.

---

## 2. Initial State

At system startup, the robot must store the known floor placement positions for each color.

These positions are fixed in the simulation world and should be configured in a YAML file or ROS 2 parameters.

Example:

```yaml
floor_targets:
  red:
    position: [0.65, -0.30, 0.03]
    orientation: [0.0, 0.0, 0.0, 1.0]

  green:
    position: [0.65, 0.00, 0.03]
    orientation: [0.0, 0.0, 0.0, 1.0]

  blue:
    position: [0.65, 0.30, 0.03]
    orientation: [0.0, 0.0, 0.0, 1.0]

  yellow:
    position: [0.95, 0.30, 0.03]
    orientation: [0.0, 0.0, 0.0, 1.0]
```

The values above are examples only. They must be replaced with the actual coordinates from the simulation world.

---

## 3. Main System Flow

```text
START
  |
  v
Load fixed floor target positions
  |
  v
Move robot arm to table scan start pose
  |
  v
Scan table using defined motion pattern
  |
  v
Detect colored boxes and store object coordinates
  |
  v
For each detected object coordinate:
      Move to object pre-grasp pose
      Detect/confirm object color
      Pick object
      Find matching floor target by color
      Move to floor target pre-place pose
      Drop object
      Return to safe pose
  |
  v
END
```

---

## 4. Coordinate Frames

The implementation should clearly separate coordinate frames.

Recommended frames:

| Frame | Purpose |
|---|---|
| `world` | Gazebo world frame |
| `base_link` | Robot base frame |
| `camera_link` | Camera frame mounted near end effector |
| `table_frame` | Optional table reference frame |
| `object_frame` | Temporary frame for detected object |
| `ee_link` | End-effector or gripper frame |

All detected object coordinates must eventually be transformed into the robot planning frame, usually `base_link` or `world`, before sending motion goals to MoveIt 2.

Use `tf2_ros` for frame transformations.

---

## 5. Stored Data Structures

### 5.1 Floor Target Map

The floor target map stores where each colored object must be placed.

```python
floor_targets = {
    "red": PoseStamped(...),
    "green": PoseStamped(...),
    "blue": PoseStamped(...),
    "yellow": PoseStamped(...),
}
```

### 5.2 Detected Object List

During table scanning, every detected object should be stored in a list.

```python
detected_objects = [
    {
        "id": "object_001",
        "color": "unknown",
        "pose": PoseStamped(...),
        "status": "detected"
    },
    {
        "id": "object_002",
        "color": "unknown",
        "pose": PoseStamped(...),
        "status": "detected"
    }
]
```

The color can be set during initial detection if reliable. Otherwise, store it as `unknown` and confirm the color when the robot moves closer to the object.

---

## 6. Table Scanning Motion

The robot must scan the table surface to find all boxes.

The scan motion starts from the center of the table. From there, the robot camera moves upward to detect the table boundary and then performs a horizontal sweeping pattern.

### 6.1 Scan Concept

The table scan follows this logic:

1. Move camera to the center of the table.
2. Move upward until the top table edge is detected.
3. Move toward the right side until the far-right table corner is detected.
4. Move downward by one scan row distance.
5. Move left across the table until the far-left edge is detected.
6. Move downward again.
7. Move right across the table.
8. Continue zig-zag scanning until the bottom edge of the table is reached.
9. Store every detected object center coordinate.

This motion is similar to a lawn-mower or raster scan pattern.

---

## 7. Table Boundary Detection

The table boundary can be detected using image processing.

Recommended approach:

1. Capture camera image.
2. Convert image to HSV or grayscale.
3. Detect table surface color or edges.
4. Use contour detection to find the table border.
5. Extract the table bounding area.
6. Use the detected contour to keep scanning inside the table region.

The robot should not move the camera outside the table area during scanning.

---

## 8. Object Detection Logic

The object detector must identify colored boxes on the table.

Supported colors:

- Red
- Green
- Blue
- Yellow

Recommended OpenCV pipeline:

```text
Camera image
  -> Convert BGR to HSV
  -> Apply HSV mask for each color
  -> Morphological filtering
  -> Find contours
  -> Filter small noise contours
  -> Find bounding box or minimum enclosing circle
  -> Estimate object center pixel
  -> Convert pixel center to 3D coordinate
  -> Transform coordinate to robot base/world frame
  -> Store object pose
```

For simulation, if exact model positions are available from Gazebo topics or TF frames, the system may use them only for debugging. The main project logic should still be written as if perception is responsible for finding object positions.

---

## 9. Duplicate Object Filtering

During scanning, the same object may be detected multiple times from different camera positions.

Before adding a detected object to the list, check whether it is already stored.

Example rule:

```text
If distance between new detection and existing object < 3 cm:
    treat as same object
else:
    add as new object
```

Example function:

```python
def is_duplicate(new_pose, detected_objects, threshold=0.03):
    for obj in detected_objects:
        dx = new_pose.pose.position.x - obj["pose"].pose.position.x
        dy = new_pose.pose.position.y - obj["pose"].pose.position.y
        dz = new_pose.pose.position.z - obj["pose"].pose.position.z
        distance = (dx*dx + dy*dy + dz*dz) ** 0.5
        if distance < threshold:
            return True
    return False
```

---

## 10. Scan Motion Pseudocode

```python
def scan_table():
    detected_objects = []

    move_to_pose(TABLE_CENTER_SCAN_POSE)

    current_pose = TABLE_CENTER_SCAN_POSE

    # Step 1: find top edge
    while not table_top_edge_detected():
        current_pose.y += SCAN_STEP
        move_to_pose(current_pose)
        process_camera_frame(detected_objects)

    # Step 2: move to far-right corner
    while not table_right_edge_detected():
        current_pose.x += SCAN_STEP
        move_to_pose(current_pose)
        process_camera_frame(detected_objects)

    direction = "left"

    # Step 3: raster scan downward
    while not table_bottom_edge_detected():
        if direction == "left":
            while not table_left_edge_detected():
                current_pose.x -= SCAN_STEP
                move_to_pose(current_pose)
                process_camera_frame(detected_objects)
            direction = "right"
        else:
            while not table_right_edge_detected():
                current_pose.x += SCAN_STEP
                move_to_pose(current_pose)
                process_camera_frame(detected_objects)
            direction = "left"

        current_pose.y -= ROW_STEP
        move_to_pose(current_pose)
        process_camera_frame(detected_objects)

    return detected_objects
```

Coordinate direction may need to be adjusted depending on the actual simulation frame orientation.

---

## 11. Pick-and-Place Motion Sequence

For each detected object, the robot must execute a safe pick-and-place sequence.

### 11.1 Pick Sequence

```text
Move to safe/home pose
Move above object position
Open gripper
Move down to grasp pose
Close gripper
Attach object in planning scene
Lift object vertically
```

### 11.2 Place Sequence

```text
Find floor target by object color
Move above matching floor tile
Move down to place pose
Open gripper
Detach object from planning scene
Move up to safe height
Return to safe/home pose
```

---

## 12. Motion Pose Definitions

For every object coordinate, create three poses:

### 12.1 Pre-Grasp Pose

A pose above the object.

```text
pre_grasp_pose.x = object_pose.x
pre_grasp_pose.y = object_pose.y
pre_grasp_pose.z = object_pose.z + 0.15
```

### 12.2 Grasp Pose

A pose close enough for the gripper to pick the object.

```text
grasp_pose.x = object_pose.x
grasp_pose.y = object_pose.y
grasp_pose.z = object_pose.z + grasp_offset
```

### 12.3 Lift Pose

A safe pose above the table after grasping.

```text
lift_pose.x = object_pose.x
lift_pose.y = object_pose.y
lift_pose.z = object_pose.z + 0.20
```

---

## 13. Placement Pose Definitions

For every floor target, create three poses:

### 13.1 Pre-Place Pose

```text
pre_place_pose.x = floor_target.x
pre_place_pose.y = floor_target.y
pre_place_pose.z = floor_target.z + 0.20
```

### 13.2 Place Pose

```text
place_pose.x = floor_target.x
place_pose.y = floor_target.y
place_pose.z = floor_target.z + place_offset
```

### 13.3 Retreat Pose

```text
retreat_pose.x = floor_target.x
retreat_pose.y = floor_target.y
retreat_pose.z = floor_target.z + 0.20
```

---

## 14. Decision Logic

The decision logic maps detected box color to matching floor target.

```python
def decide_target_pose(object_color, floor_targets):
    if object_color not in floor_targets:
        raise ValueError(f"No floor target configured for color: {object_color}")

    return floor_targets[object_color]
```

Example:

```text
Red box    -> Red floor tile
Green box  -> Green floor tile
Blue box   -> Blue floor tile
Yellow box -> Yellow floor tile
```

---

## 15. Full Task Execution Pseudocode

```python
def execute_sorting_task():
    floor_targets = load_floor_targets()

    move_to_home_pose()

    detected_objects = scan_table()

    if len(detected_objects) == 0:
        log_warn("No objects detected on table")
        return

    for obj in detected_objects:
        object_pose = obj["pose"]

        move_to_pre_grasp(object_pose)

        object_color = detect_color_from_camera()
        obj["color"] = object_color

        if object_color not in floor_targets:
            log_error(f"Unknown object color: {object_color}")
            continue

        pick_object(object_pose)

        target_pose = floor_targets[object_color]

        place_object(target_pose)

        obj["status"] = "placed"

    move_to_home_pose()
```

---

## 16. ROS 2 Node Responsibilities

Recommended package structure:

```text
robot_sorting_project/
  robot_description/
  robot_moveit_config/
  perception_node/
  motion_planner_node/
  decision_node/
  task_executor_node/
  config/
  launch/
```

### 16.1 Perception Node

Responsible for:

- Reading camera images.
- Detecting colored boxes.
- Detecting table boundaries.
- Publishing object detections.

Topics:

```text
/camera/image_raw
/detected_objects
/table_boundary
```

### 16.2 Motion Planner Node

Responsible for:

- Sending goals to MoveIt 2.
- Planning Cartesian or joint-space motion.
- Executing safe approach, grasp, lift, place, and retreat motions.

Services or actions:

```text
/move_to_pose
/pick_object
/place_object
```

### 16.3 Decision Node

Responsible for:

- Mapping object color to floor target.
- Returning the correct placement pose.

Services:

```text
/get_target_for_color
```

### 16.4 Task Executor Node

Responsible for:

- Running the complete workflow.
- Calling perception, decision, and motion modules.
- Tracking task state.

States:

```text
IDLE
LOAD_TARGETS
SCAN_TABLE
OBJECT_FOUND
MOVE_TO_OBJECT
DETECT_COLOR
PICK
MOVE_TO_TARGET
PLACE
COMPLETE
ERROR
```

---

## 17. Recommended State Machine

```text
IDLE
  -> LOAD_TARGETS
  -> MOVE_HOME
  -> SCAN_TABLE
  -> STORE_OBJECT_COORDINATES
  -> SELECT_NEXT_OBJECT
  -> MOVE_TO_OBJECT
  -> CONFIRM_COLOR
  -> PICK_OBJECT
  -> GET_TARGET_POSITION
  -> MOVE_TO_TARGET
  -> PLACE_OBJECT
  -> UPDATE_OBJECT_STATUS
  -> SELECT_NEXT_OBJECT
  -> COMPLETE
```

If an error occurs:

```text
Any state -> ERROR -> MOVE_HOME -> IDLE
```

---

## 18. Safety Rules

The robot must follow these safety rules:

1. Always move to a pre-grasp pose before moving down to the object.
2. Always lift the object before moving horizontally.
3. Always move to a pre-place pose before dropping the object.
4. Do not execute motion if the target pose is outside the reachable workspace.
5. Do not continue if the object color is unknown.
6. Avoid table collision by maintaining a safe Z height during scanning and movement.
7. Use MoveIt 2 planning scene collision objects for the table, floor tiles, and robot environment.

---

## 19. Collision Objects

The MoveIt 2 planning scene should include:

- Table
- Table legs if required
- Colored boxes
- Floor tiles
- Robot base

When the robot picks an object:

```text
Add object as attached collision object to gripper
```

When the robot places an object:

```text
Detach object from gripper
Add object back to world collision scene at placed position
```

---

## 20. Error Handling

### 20.1 No Objects Detected

Action:

```text
Log warning
Return robot to home pose
End task safely
```

### 20.2 Unknown Color

Action:

```text
Skip object
Log error
Continue with next object
```

### 20.3 Motion Planning Failed

Action:

```text
Retry planning with adjusted Z offset
If retry fails, skip object
Return to safe pose
```

### 20.4 Grasp Failed

Action:

```text
Open gripper
Move to pre-grasp pose
Retry grasp once
If failed again, skip object
```

---

## 21. Configurable Parameters

Recommended parameters:

```yaml
motion:
  scan_height: 0.45
  scan_step: 0.05
  row_step: 0.08
  pre_grasp_height: 0.15
  lift_height: 0.20
  pre_place_height: 0.20
  max_planning_attempts: 3

perception:
  min_contour_area: 200
  duplicate_distance_threshold: 0.03
  color_confirm_required: true

gripper:
  open_position: 0.04
  closed_position: 0.00
```

---

## 22. Expected Final Behavior

At the end of execution:

- All colored boxes on the table must be detected.
- Each object coordinate must be stored.
- The robot must visit each object coordinate.
- The robot must identify the object color.
- The robot must pick each object.
- The robot must place each object on the matching colored floor tile.
- The robot must return to the home pose after completing the task.

---

## 23. Acceptance Criteria

The implementation is complete when:

1. The robot can scan the table without collision.
2. The robot can detect red, green, blue, and yellow boxes.
3. The robot stores detected object coordinates in a list.
4. The robot avoids duplicate detections.
5. The robot moves to each stored coordinate.
6. The robot confirms the object color.
7. The robot picks the object using the gripper.
8. The robot places the object on the matching colored floor tile.
9. The full workflow runs from one launch file.
10. The project includes screenshots or video evidence of the full simulation.

---

## 24. Notes for Codex Implementation

Codex should implement the system in modular ROS 2 packages.

Use Python for fast development unless C++ is explicitly required.

Preferred implementation stack:

- ROS 2 Humble
- MoveIt 2
- Gazebo
- RViz2
- OpenCV
- cv_bridge
- tf2_ros
- geometry_msgs
- sensor_msgs
- std_msgs
- custom object detection messages if needed

The implementation should avoid hardcoding object positions. Only floor target positions may be hardcoded or configured because they are fixed placement zones.

Detected table objects must come from perception or simulation topics and must be converted into robot-reachable poses before motion execution.
