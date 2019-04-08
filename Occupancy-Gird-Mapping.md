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

1. Compute r and <a href="https://www.codecogs.com/eqnedit.php?latex=\phi" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\phi" title="\phi" /></a>

2. Evaluate the three different cases of the algorithm

###Generate the Map

Thus far we've coded the Occupancy Grid Mapping Algorithm in C++ and generated an occupancy grid map 2D vector. Now, we'll code a visualization function that will loop through each cell. 

Next, we will differentiate between occupied, free and unknown cells depending on their log-odd value. Finally, we'll plot each cell on a graph to generate the map.

Using a GPU enable work-space (Ubuntu 16.04)

###Clone the Lab from Github

``
$ cd /home/workspace
$ git clone https://github.com/udacity/RoboND-OccupancyGridMappingAlgorithm
``
### Edit the main function 

``cpp
void visualization()
{
    //TODO: Initialize a plot named Map of size 300x150

    //TODO: Loop over the log odds values of the cells and plot each cell state. 
    //Unkown state: green color, occupied state: black color, and free state: red color 

    //TODO: Save the image and close the plot 
}
``

Below are useful commands that can be used to generate plots with the matplotlib library:

Set Title:

` plt::title("Your Title");`

Set Limits:

``plt::xlim(x-axis lower limit, x-axis upper limit );``

Plot Data:

```plt::plot({ x-value }, { y-value }, "Color and Shape");```

Save Plot:

`plt::save("File name and directory");`

Close Plot:

``plt::clf();``

Use this link for more info on the [matplotlib](https://github.com/lava/matplotlib-cpp) C++ Library 


### Compile the program
`
$ cd RoboND-OccupancyGridMappingAlgorithm/
$ rm -rf Images/* #Delete the folder content and not the folder itself!
$ g++ main.cpp -o app -std=c++11 -I/usr/include/python2.7 -lpython2.7
`
### Run the program

The program will generate the map and store it in the `/home/workspace/RoboND-OccupancyGridMappingAlgorithm/Images` directory.

### Multi-sensor Fusion

Thus far we've covered mapping for robots with only one sensor i.e an ultra-sonic sensor or LIDAR sensor or even an RGB-D sensor. Most times, mobile robots are equipped with a combination of these sensors. Mapping with a mobile robot equipped with a combination of these senors will lead to a more precise map. An important question arises, how can we combine the information from a LIDAR and RGB-D sensor or any other combination into a single map?

It would be convenient to implement the Occupancy Grid Mapping Algorithm and solve for each sensor model. However, this approach is ineffective because each sensor has different characteristics. Additionally, sensors are sensitive to different obstacles.

An RGB-D camera might detect an obstacle at a particular location but that same object might not be seen by the laser beams of a LIDAR, thus the LIDAR will process it as a free space. 

The most optimal approach to the multi-sensor fusion problem is to build separate maps for each sensor type independently of each other and then integrate them.

Below we have 2 independent 2x2 maps created by each sensor.

[image7]

Both maps do not look the same, despite being in the same environment, since each sensor has a different sensitivity. 

Let's denote the map built by the <a href="https://www.codecogs.com/eqnedit.php?latex=k^{th}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?k^{th}" title="k^{th}" /></a> sensor as <a href="https://www.codecogs.com/eqnedit.php?latex=m_k" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_k" title="m_k" /></a> and combine the maps. 

If the measurements are independent of each other, we can easily combine the maps using De Morgan's Law

[image8]

The resultant map now combines the estimated occupancy values of each cell. To obtain the most likely map, we need to compute the maximum value of each cell. An alternate approach would be to perform a null operation between values of each cell. The resulting map now perfectly combines the measurement from different sensors.

### EXAMPLE 1
Given two maps <a href="https://www.codecogs.com/eqnedit.php?latex=m_1" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_1" title="m_1" /></a> and <a href="https://www.codecogs.com/eqnedit.php?latex=m_2" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_2" title="m_2" /></a>


Map1 - [0.9, 0.6, 0.1, 0.5]

Map2 - [0.3, 0.4, 0.4, 0.3] 

We'll apply sensor fusion to combine the measurement of <a href="https://www.codecogs.com/eqnedit.php?latex=m_1" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_1" title="m_1" /></a> and <a href="https://www.codecogs.com/eqnedit.php?latex=m_2" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_2" title="m_2" /></a> in a resulting map. 

The `sensorFusion()` function takes the following form:

``cpp
void sensorFusion(double m1[][mapWidth], double m2[][mapWidth])
{
//INSERT CODE
}
``

Below is the full implementation!

```cpp
#include <iostream>
#include <math.h>
using namespace std;

const int mapWidth =  2;
const int mapHeight = 2;

void sensorFusion(double m1[][mapWidth], double m2[][mapWidth])
{
    for (int x = 0; x < mapHeight; x++) {
        for (int y = 0; y < mapWidth; y++) {
            double p = 1 - (1 - m1[x][y]) * (1 - m2[x][y]);
            cout << p << " ";
        }
        cout << endl;
    }
}

int main()
{

    double m1[mapHeight][mapWidth] = { { 0.9, 0.6 }, { 0.1, 0.5 } };
    double m2[mapHeight][mapWidth] = { { 0.3, 0.4 }, { 0.4, 0.3 } };
    sensorFusion(m1, m2);

    return 0;
}
```

### 3D Mapping
So far we've only dealt with 2D maps that simply describe a "slice" of the 3D world. In a resource constrained system, it can be very computationally expensive to maintain these maps. 3D maps are even more costly! Robots live in a 3D world, and we want to represent that world and the 3D structures within it as accurately and reliably as possible. 3D mapping would give us the most reliable collision avoidance, and motion and path planning especially for flying robots or mobile robots with manipulators. Now we focus on two important topics:

1. How to collect 3D data?

2. How is the data represented?

To create 3D maps, robots sense the environment by taking 3D range measurements. This can be accomplished with:

3D lidar- a single sensor with an array of laser beams stacked horizontally. Alternatively, a 2D lidar can be titled (hotizontally moving up and down) or rotated (360 degrees to obtain 3D coverage.)

RGB-D Camera - is a single visual camera combined with a laser rangefinder or infrared depth sensor. It allows the robot to determine the depth of the image and ultimately the distance from an object. A stereo camera is a pair of offset cameras and can be used to directly infer the distance of close object, similar to the way humans do with their two eyes.

A single camera system is cheaper and smaller, but the software algorithms needed for monocular SLAM are much more complex. Depth cannot be directly inferred from the sensor data of a single image from a single camera. Instead, it is calculated by analyzing data from a sequence of frames in a video.

### 3D Data Representations

Here we discuss how to represent 3D data, and the desired characteristics of an optimal representation. Probabilistic data representations can be used to accommodate for sensor noise and dynamic environments. It is important to be able to distinguish data that represents an area that is free space vs an area that is unknown or not yet mapped. This will allow the robot to plan an unobstructed path and build a complete map.

Memory on a mobile robot is typically a limited resource. Allocating memory efficiently is very important! The map should also be accessible in the robot's main memory while mapping a large area over a long period of time. To accomplish this, we need a data representation that is compact and allows for efficient updates and queries. Some data representations of 3D environments that we will encounter are:

* Point clouds - a set of data points corresponding to range measurements, each defined by x, y, z coordinates. 

A disadvantage of point cloud data is that the information only exists about where things are in the world. The data looks the same whether the space is unoccupied or unknown. They can store a large amount of measurement points. This means, that with each scan, we will need to allocate more memory. Therefore, point cloud data is not memory-efficient.

Voxels - a volumetric data representation using a grid of cubic volumes of equal size (i.e the probabilistic representation.) Therefore, we can estimate whether the voxel gird is occupied, free, or unknown space. 

One disadvantage of a 3D voxel grid is that the size of the area must be known or approximated before the measurement, which is not always possible. 

Another disadvantage is that the complete map must be allocated in memory. Therefore, the overall memory requirement is high.

Octrees - memory efficient tree based data representations. In the image below, we see a volumetric representation (on the left) and the tree-based representation (on the right). These trees can be dynamically expanded to different resolutions and different areas where every voxel can be subdivided into 8 voxels recursively. The size of the map does not need to be known beforehand because mapped volumes aren't initialized until the robot needs to add new measurements. 

Octrees have been used to adapt occupancy grid mapping from 3D to 3D by introducing a probabilistic representation of occupied vs freespace

### Desired characteristics of an optimal representation

Probabilistic data representations can be used to accommodate for sensor noise and dynamic environments.

It is important to be able to distinguish data that represents an area that is free space versus an area that is unknown or not yet mapped. This will enable the robot to plan an unobstructed path and build a complete map.

Memory on a mobile robot is typically a limited resource, so memory efficiency is very important. The map should also be accessible in the robot’s main memory, while mapping a large area over a long period of time. To accomplish this, we need a data representation that is compact and allows for efficient updates and queries.

Further studying elevation maps and multilevel surface maps can be accomplished starting with the information given below:

**2.5D maps**, also known as height maps, store the surface of the entire environment as the maximum height measured at every point. They are memory efficient, with constant access time. This type of mapping is not very useful if you have terrain with trees or overhang structures, where the robot could move underneath. Also, height maps are non-probabilistic. Similar to point clouds, there is also no distinction between free and unknown space.

**Elevation maps** are 2D grids that store an estimated height, or elevation, for each cell. A Kalman filter is used to estimate the height, and can also incorporate the uncertainty of the measurement process itself, which typically increases with the measured distance. One problem with elevation maps is the vertical wall - you can tell there is a vertical object but don’t know exactly how tall it is.

**Extended elevation maps** store a set of estimated heights for every cell, and include cells that contain gaps. You can check whether the variance of the height of all data points within each cell is large. If so, you can investigate whether the corresponding set of points contains a gap exceeding the height of the robot (known as a “gap cell”), and ultimately use gap cells to determine traversability.

In **multi-level surface **(MLS) map representations, each 2D cell stores “patches”, of which there can be multiple per cell. Each patch contains 3 key pieces of information 

1. the height mean

2. the height variance

3. the depth value. 

The height mean is the estimated height of the individual vertical area, also referred to as an interval. 

The uncertainty of the height is stored as the height variance, with the assumption that the error is represented by a Gaussian distribution. 

The depth value is defined by the difference between height of the surface patch and the height of the lowest measurement that is considered as belonging to that vertical object (ex the depth of the floor would be 0). 

Individual surfaces can be directly calculated, allowing the robot to deal with vertical and overhanging objects. This method also works very well with multi-level traversable surfaces, such as a bridge that you could travel over top of, or underneath, or a structure like a parking garage. An MLS map isn’t a volumetric representation, but a discretization in the vertical dimension. Unknown areas are not represented, and localization for this method is not straightforward.

### Octomap

We've covered some 3D data representation previously, now we'll move on to an implementation. The OctoMap framework is an open-source C++ library and ROS package based on Octrees and it can be used to generate volumetric 3D models. Keep in mind that OctoMap is not a 3D slim solution. Instead,it is the mapping framework and requires a pose estimate. It converts and integrates point clouds into 3D occupancy maps. OctMap uses a probabilistic occupancy estimation modeled as a recursive Binary Bayes filter.

The Binary Bayes Filter is a static state filter which assumes the environment doesn't change. Efficient updates are achieved using the log odds notation. Occupancy is represented volumetrically with modeling of free, occupied and unmapped areas.

Upper and lower bounds are placed on the log-odds value of the occupancy estimate. This policy limits the number of updates required to change the state of the voxel. Octomap supports multi-resolution map queries, where the minimum voxel size determines the resolution. Tree pruning is also used to reduce redundant information between discrete occupancy states. Pruning is accomplished by defining a threshold probability that the voxel is occupied or free. Children that are identical to the parent in the tree can be pruned.

Memory efficient representation is accomplished using a compression method that produces compact map files. Coherent map volumes are locally combined, including both mapped free areas and occupied space.