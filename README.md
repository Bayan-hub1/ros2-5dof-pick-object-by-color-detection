# Franka Panda Cube Sorting Simulation

ROS 2 and Gazebo simulation for a Franka Panda arm that detects colored cubes, picks them with the gripper, and places each cube into the matching colored basket.

The project runs inside Docker and includes:

- Gazebo world with red, green, and blue cubes and baskets
- Panda arm and gripper model
- Camera-based color detection
- Depth-assisted pick logic
- Gazebo grasp-fix support for stable object holding
- Automated pick-and-place coordinator

## Requirements

- Docker
- Docker Compose
- X11 display access for Gazebo GUI

## Run

Allow the Docker container to use your display:

```bash
xhost +SI:localuser:root
```

Build the Docker images:

```bash
docker compose build
```

Start the full simulation:

```bash
docker compose up -d
```

Check running containers:

```bash
docker ps
```

Stop the project:

```bash
docker compose down
```

## Rebuild After Code Changes

Rebuild the ROS 2 workspace inside Docker:

```bash
docker compose run --rm workspace_builder
```

Restart Gazebo after rebuilding:

```bash
docker restart gazebo_sim
```

If Gazebo is not running:

```bash
docker compose up -d gazebo_sim
```

## Useful Logs

Follow all Gazebo simulation logs:

```bash
docker logs -f gazebo_sim
```

Show recent Gazebo logs:

```bash
docker logs --tail 200 gazebo_sim
```

Filter sorting, motion, grasp, and perception messages:

```bash
docker logs gazebo_sim 2>&1 | grep -E "sorting_coordinator|motion_executor|gazebo_grasp_fix|color_detector|depth_monitor"
```

Check cube pickup and release events:

```bash
docker logs gazebo_sim 2>&1 | grep -E "Selected|centered|Closing on|Attached|Released|Opening gripper|Completed sorting"
```

Check depth feedback:

```bash
docker logs gazebo_sim 2>&1 | grep "Depth feedback"
```

Check basket placement target joints:

```bash
docker logs gazebo_sim 2>&1 | grep "Stored basket approach arm positions"
```

## Useful Gazebo Commands

Check cube positions:

```bash
docker exec gazebo_sim gz model -m cube_red -p
docker exec gazebo_sim gz model -m cube_green -p
docker exec gazebo_sim gz model -m cube_blue -p
```

Check the robot model pose:

```bash
docker exec gazebo_sim gz model -m panda_sorter -p
```

## Notes

- Red basket is reached with arm joint 1 at about `+90 deg`.
- Green basket is reached with arm joint 1 at about `180 deg`.
- Blue basket is reached with arm joint 1 at about `-90 deg`.
- During basket drop motion, `panda_joint6` is configured above `130 deg`.
- Pickup closes the gripper only after the target color is centered and the depth/approach gate says the gripper is near the cube.
