# Occupancy Grip Mapping Algorithm

Implements a binary Bayes filter to estimate the occupancy value of each grid cell. Initially the algorithm takes the previous occupancy of the cells, the poses and the measurements as parameters. Now the algorithm loops through all the girds. For each cell the algorithm tests if each grid cell is being sensed by the rangefinder sensors.

[image 5]

A mobile robot is sensing the environment. The cells that fall under the measurement cones are highlighted in white and black. While looping through all the cells, the algorithm will consider those white and blacks cells as cells falling under the perceptual field of the measurements. The algorithm will now update the cells that fall under the measurement cones by computing their belief by using the **Binary Bayes algorithm**. The new state of the cell is computed by adding the previous belief to the **inverse sensor model**. The inverse sensor model represents the log odd ratio of the probability of the posterior map, given measurements and poses. Subtracting the initial belief, which is the initial state of the map in its log odd form. 

For cells that do not fall under the measurement cone, their occupancy values remain unchanged. The algorithm then returns the updated occupancy values of the cells and then another cycle of iteration begins.

Let's write some C++ code:

Imagine we have a robot equipped with 8 sonar rangefinder sensors circulating in a environment with a mission to map it. The robot is provided with its exact poses at each timestamp. The code structure is as follows:

### Data Files
``measurement.txt`` is the measurements from the sonar rangefinder sensors attached to the robot at each time stamp recorded over a period of 413 seconds. (timestamp, measurements 1:8).

``poses.txt`` contains the exact robot poses at each timestamp recorded over a period of 413 seconds. (timestamp, x, y, theta)

### Global Functions
inverseSensorModel():
occupancyGridMapping():

### Main Function
File Scan: scans both the measurement and poses files to retrieve the values. At each time stamp, the values are passed to the occupancy grid mapping function.

Display Map will display the map after processing all the measurements and poses.

### Steps to code the occupancyGridMapping() function:

1. Generate a grid (size 300x150) and then loop through all the cells
2. Inside the loop, compute the center of mass of each cell <a href="https://www.codecogs.com/eqnedit.php?latex=x_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?x_i" title="x_i" /></a> and <a href="https://www.codecogs.com/eqnedit.php?latex=y_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?y_i" title="y_i" /></a>
3. Inside the loop, check if each cell falls under the perceptual field of the measurements.

NOTE: A cell will usually fall under the perceptual field of measurements if the distance between the cell centroid and the robot pose is smaller or equal to the maximum measurement <a href="https://www.codecogs.com/eqnedit.php?latex=z_{max}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?z_{max}" title="z_{max}" /></a>