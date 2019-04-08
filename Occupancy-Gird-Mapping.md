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
###TODO: Convert the following into individual functions. 

filescan(): scans both the measurement and poses files to retrieve the values. At each time stamp, the values are passed to the occupancy grid mapping function.

displaymap() will display the map after processing all the measurements and poses.

### Steps to code the occupancyGridMapping() function:

1. Generate a grid (size 300x150) and then loop through all the cells
2. Inside the loop, compute the center of mass of each cell <a href="https://www.codecogs.com/eqnedit.php?latex=x_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?x_i" title="x_i" /></a> and <a href="https://www.codecogs.com/eqnedit.php?latex=y_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?y_i" title="y_i" /></a>
3. Inside the loop, check if each cell falls under the perceptual field of the measurements.

NOTE: A cell will usually fall under the perceptual field of measurements if the distance between the cell centroid and the robot pose is smaller or equal to the maximum measurement <a href="https://www.codecogs.com/eqnedit.php?latex=z_{max}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?z_{max}" title="z_{max}" /></a>

Please see repo for Coding the Occupancy Grid Algorithm!

### Inverse Sensor Model

In the Occupancy Grid Mapping Algorithm, the inverse sensor model is the probability of the map given the measurements and the poses in the log odds representation. The log odds representation is use to avoid any numerical instabilities near 0 or 1.

If we recover the probability of the map given the data from the log odds representation. It becomes obvious how the probability of the map is bounded by 0 & 1.

A mobile robot equipped with range sensors, can instantaneous detect obstacles and return measurements in a conical field of view. At the border of this cone, the robot can only sense a portion of the cells and thus the probabilities are weak.

 Due to weak probabilities it is hard and complex to compute the state of the cells at the border of the cone. To simplify this problem and estimate the state of the cells within, at the border and outside of the measurement cone, an inverse sensor model algorithm is needed. With this algorithm, we can estimate and see if the state of the cell is free, occupied or unknown. The algorithm takes each cell, the poses and measurements as parameters. First the range for the center of mass of the cell is computed. <a href="https://www.codecogs.com/eqnedit.php?latex=x_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?x_i" title="x_i" /></a> and <a href="https://www.codecogs.com/eqnedit.php?latex=y_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?y_i" title="y_i" /></a> is the center of mass of the cell<a href="https://www.codecogs.com/eqnedit.php?latex=m_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_i" title="m_i" /></a>. 

**R** is the range for the center of mass computed with respect to the center of mass and robot position. Next, the beam index K is computed with respect to the center of mass of cell and the robot pose.

Two parameters are introduced:

<a href="https://www.codecogs.com/eqnedit.php?latex=\beta" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\beta" title="\beta" /></a>- the opening angle of the beam.

<a href="https://www.codecogs.com/eqnedit.php?latex=\alpha" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\alpha" title="\alpha" /></a> - the width of the region.

If a cell lies outside the measurement range of the sensor beam or more than <a href="https://www.codecogs.com/eqnedit.php?latex=\frac{\alpha}{2}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\frac{\alpha}{2}" title="\frac{\alpha}{2}" /></a> behind its detected range, then the state of this cell is considered unknown and its initial or prior state <a href="https://www.codecogs.com/eqnedit.php?latex=l_0" target="_blank"><img src="https://latex.codecogs.com/gif.latex?l_0" title="l_0" /></a> in it's log-odd form is returned.

The cell is considered occupied if it ranges between negative and positive <a href="https://www.codecogs.com/eqnedit.php?latex=\frac{\alpha}{2}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\frac{\alpha}{2}" title="\frac{\alpha}{2}" /></a> of the detected range.

Finally, the cell is considered free if the range of the cell is shorter than the measured range by more than <a href="https://www.codecogs.com/eqnedit.php?latex=\frac{\alpha}{2}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\frac{\alpha}{2}" title="\frac{\alpha}{2}" /></a>


* <a href="https://www.codecogs.com/eqnedit.php?latex=m_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_i" title="m_i" /></a> : map at instant i or current cell that is being processed 

* <a href="https://www.codecogs.com/eqnedit.php?latex=x_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?x_i" title="x_i" /></a> , <a href="https://www.codecogs.com/eqnedit.php?latex=y_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?y_i" title="y_i" /></a> center of mass of the current cell <a href="https://www.codecogs.com/eqnedit.php?latex=m_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_i" title="m_i" /></a>

* r: range of the center of mass computed with respect to robot pose and center of mass 

* k: The sonar rangefinder cone that best aligns with the cell being considered, computed with respect to the robot pose <a href="https://www.codecogs.com/eqnedit.php?latex=(x,y,\theta)" target="_blank"><img src="https://latex.codecogs.com/gif.latex?(x,y,\theta)" title="(x,y,\theta)" /></a> , center of mass <a href="https://www.codecogs.com/eqnedit.php?latex=(x_i,y_i)" target="_blank"><img src="https://latex.codecogs.com/gif.latex?(x_i,y_i)" title="(x_i,y_i)" /></a> and sensor angle. 

* <a href="https://www.codecogs.com/eqnedit.php?latex=\beta" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\beta" title="\beta" /></a>: The opening angle of the conical region formed out of the measurement beams. 

* <a href="https://www.codecogs.com/eqnedit.php?latex=\alpha" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\alpha" title="\alpha" /></a>: the of obstacles which is almost equal to the size of the cell.

[image 6][Algorithm for inverse sensor models]

Code that includes the `inverseSensorModel()` function is provided in this repo as `inverseSensorModel.cpp` 

In general it consists of two separate tasks:

1. Compute r 
2. Compute <a href="https://www.codecogs.com/eqnedit.php?latex=\phi" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\phi" title="\phi" /></a>


Evaluate the three different cases of the algorithm