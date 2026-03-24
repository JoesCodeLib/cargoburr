Currently I'm making a code for a self driving autonomous car for a competition I'm attending. 
This competition invovles following the cones. There are orange cones that are setup on both sides that makes a road in the middle for the car to follow through. The car should autonomously go through the course with both gps assistance and also without any gps and only by obstacle avoidance. 
Currently here is the list of hardware that I have: 
- Body: Henes T870 TANK
- LiDAR: Livox Mid 360
- Camera: Intel RealSense D456
- GPS: Moving baseline C-RTK 2HP
- Controller (We are using pixhawk as our controller with ackermann settings)
    - Pixhawk 6x
- Mission computer
    - Laptop
- 베터리: Li-Po (1kWh 6S 50P)

For the camera, I'm planning to use it for lane following, but for this specific workspace, I need a program that is able to follow a path set by orange cones by using the livox mid360 lidar. 
There are no preplanned route and the final route will be given on the day of the competition so we need to use SLAM or something else to autonomously follow the lane. 
For my environment, I'm using Ubuntu 22.04 LTS with ROS2 Humble. 

I need to test that this works in SITL first as well so I need you to make a gazebo world with cones setup as well. If you are unable to, at least tell me the steps to make the course myself. This means I also need a ackermann model that has the livox mid360. 

The official competition announcement and instructions is given in the same directory but please keep in mind that it is in Korean. Most importantly, since I know you'll get confused, this current codebase is ONLY for cone following and NOT for line following. 

Summary, write me a code where, using the livox mid360 lidar, my T870 Tank toy car will navigate through a lane setup by orang cones, and when it finishes, stops. 

Update: The livox mid360 lidar is mounted 90 degrees facing right. This means if the car is facing North, the lidar is facing East. 