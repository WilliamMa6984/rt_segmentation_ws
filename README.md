# Real Time Semantic Segmentation in Realistic Antarctica Gazebo Simulator

## Packages
PX4 Msgs - (git clone https://github.com/PX4/px4_msgs.git)

vision - Computer vision and image processing nodes

streamer - Compressed image transport for distributed ROS2 nodes

offboard_control - UAV control and pathing nodes

### Other packages
uas_gazebo_sim - (https://github.com/saef-uas/uas_gazebo_sim/tree/dev/william), UGV moss avoidance mission branch

## Run scripts
run - executes everything (SITL)

runSim - starts up Gazebo sim + camera/sensor bridge

runDistSim - runSim + runStream (for distributed ROS2)

runStream - publishes camera feed via compressed image transport (`main` branch), or receives the compressed image and republishes uncompressed to new node (`HITL`)

runControl - moves UAV -> follows UGV

runVision - runs U-Net semantic segmentation predictor on camera frames (https://github.com/WilliamMa6984/Pytorch-UNet-AntarcticMoss); runs image -> map converter

runUGV - runs UGV mission from ~/Software/qut_uas_ws/src/uas_gazebo_sim; records UGV global position via ROS2 bag

### Other bash scripts
Example setup and scripts for the initialisation of the environment and for the .bashrc file can be found in docs/examples

## Branches
Main:
  - run scripts for vision, UAV control, and camera streaming (to secondary computer for HITL)
HITL:
  - includes runJetson script for full script that is called on the 2nd computer/hardware
  - updates runStream to receive compressed images and republish to new node

# Setup
## Git pull
This repo uses Git LFS to store large files, please use that when pulling.

## Simulator Setup
Either copy aspa135_m3 world and gz_x500_segment_cam_down airframe models to PX4 install folder and run the PX4-gz simulator from there, or clone from modified PX4 repos:
- https://github.com/WilliamMa6984/PX4-Autopilot
- https://github.com/WilliamMa6984/PX4-gazebo-models
Or start sim from uas_gazebo_sim repo (TODO)

### UGV mission spawn points
Change UGV spawn location in `load_ugv_moss_mission.sh` line 37
Change target location (manequin target spawn) in `target_position_manual.py` line 53
Change initial UGV start location in `parameters.h` (start nearby target location to ensure prompt UAV response)


## Distributed ROS2
1.  On Ubuntu, add 'allow' rules for both machines' UFW (firewall):

        sudo ufw allow in proto udp to \
        224.0.0.0/4
        sudo ufw allow in proto udp from \
        224.0.0.0/4
        sudo ufw allow in proto udp to \
        192.168.X.X
        sudo ufw allow in proto udp from \
        192.168.X.X
        sudo ufw allow in proto tcp to \
        192.168.X.X
        sudo ufw allow in proto tcp from \
        192.168.X.X

    Where IP address 192.168.X.X is the host or client (Jetson) IP
    address.

2.  On the computer running the Gazebo simulator, ensure
    FASTDDS_BUILTIN_TRANSPORTS option is unset before running the
    FastDDS discovery server

        unset FASTDDS_BUILTIN_TRANSPORTS
        fastdds discovery --server-id 0\
        -t 192.168.X.X -q 12345

3.  Before running any ROS2 nodes, set the FastDDS discovery server IP
    address and configurations for stable large image data transfers.
    For simplicity, it is recommended to add these to the .bashrc file:

        export ROS_DISCOVERY_SERVER=\
        TCPv4:[192.168.X.X]:12345
        export ROS_SUPER_CLIENT=TRUE
        export FASTDDS_BUILTIN_TRANSPORTS=\
        LARGE_DATA

    Where 192.168.X.X is the IP address of the computer running the
    FastDDS discovery server

4.  Repeat on the other computer with the IP addresses inverted
