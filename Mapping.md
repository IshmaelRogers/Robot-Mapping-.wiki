There are 2 main challenges to consider when mapping with mobile robots.

1. The Map and Pose are unknown to the robot


In the localization Wiki, we assumed a known map and our goal was to estimate the robot's pose. In this section, the map is unknown to us. Therefore, we'll have to work based on one of the following assumptions:

* Known poses and estimate the map
* Unknown poses, and estimate the map and the poses relative to it.

The Occupancy Grid Algorithm can be used when estimating a map with unknown poses. This algorithm deals with the large number of variables associated with this problem very well. 

2. 2. The ** Hypothesis Space** is very big! 

_Definition:_ Hypothesis space - the space of all possible maps that can be formed during mapping.

The hypothesis space highly dimensional because maps are defined over a continuous space. When robots are deployed in open environments they must sense an infinite number of objects. The Occupancy Grid Mapping Algorithm is a discrete approximation of the map. Despite this discrete approximation, the space of all possible maps is still pretty high.

Overall, the challenge is to estimate the full **posterior map**, for maps with high dimensional space. The Bayes Filtering approach used in localization to estimate the posterior pose will diverge and an extension to it should be used in mapping to accommodate for the huge hypothesis space.

### The difficulties in mapping

In order to map an environment we need information about the walls and objects in the map. For example, if we deploy a mobile robot with a laser range finder sensor, the robot will collect sensory information that allow it to detect obstacles in an environment. Using a mapping algorithm, we group this data into a resulting map.

There are several possible data points to be represented by instantaneous maps that the robot needs to combine in order to estimate the actual map.

The size of the environment - Mapping large areas is difficult because of the large amounts of data that needs to be processed. The robot's on-board micro-controller needs to be able collect all the instantaneous poses and obstacles and then form a resulting map and localize the robot with respect to this map. Mapping becomes more of a challenge when the size of the map is larger than the robot's perceptual range. 

Noise - is always present in perception sensors such as odometry sensors and actuators. During the mapping process we must carefully filter the noise from these sensors and actuators. The larger the noise the more difficult mapping problem is.

Perceptual ambiguity - Ambiguity occurs when two places look alike and the robot must correlate between these two places. The robot must travel through these different points in time.

A robot traveling in a cyclic manner - when traveling in cycles the robot odometry incrementally accumulates error. At the end of the cycle the error value is usually very large.

### Mapping with Known Poses

**Mapping with known poses** is the process of generating a map under the assumption that the robot poses are known and non-noisy. The mapping with known poses problem can be represented with a graph as shown below. The _x_ represent the poses, _z_ represents the measurements and _m_ represents the map.

The Occupancy Grid Mapping Algorithm can estimate the posterior map given **noisy measurements** and **known poses**. In most robotics applications, odometry data is noisy and the robot's poses are unknown.

Mapping usually occurs after SLAM. The usefulness of mapping is in its post-processing. In SLAM, the problem changes from mapping with known poses to mapping with unknown poses. During SLAM, the robot builds a map of the environment and localizes itself relative to it.

After SLAM, the Occupancy Grid Mapping Algorithm uses the exact robot poses filtered from SLAM. With the **known poses** from SLAM and **noisy measurements**, the mapping algorithm generates a map fit for **path planning** and **navigation**.

### Posterior Probability

In the **Graphical Model of mapping with known poses**, our goal is to:

1. Implement a mapping algorithm
2. Estimate the map given noisy measurements (assuming known poses).

The Mapping with Known Poses problem can be represented with <a href="https://www.codecogs.com/eqnedit.php?latex=P(m&space;|&space;z_{1:t},&space;x_{1:t})" target="_blank"><img src="https://latex.codecogs.com/gif.latex?P(m&space;|&space;z_{1:t},&space;x_{1:t})" title="P(m | z_{1:t}, x_{1:t})" /></a>function. With this function, we can compute the posterior over the map given all the measurements up to time _t_ and all the poses up to time _t_ represented by the robot trajectory.

When estimating the map, we’ll **exclude** the controls, _u_ since the robot path is provided to us from SLAM. 

NOTE: The robot controls,_ u _will be included later in SLAM to estimate the robot’s trajectory.

2D Mapping
Only the estimate of the posterior for two-dimensional maps will be considered for now. In the real world, a mobile robot with a two-dimensional laser rangefinder sensor is generally deployed on a flat surface to capture a slice of the 3D world. Those two-dimensional slices will be merged at each instant and partitioned into **grid cells** to estimate the posterior through the Occupancy Grid Mapping algorithm. Three-dimensional maps can also be estimated through the Occupancy Grid Algorithm, but at much higher computational memory because of the large number of noisy three-dimensional measurements that need to be filtered out.

### Grid Cells

In order to estimate the posterior map, the occupancy grid will uniformly partition the 2D space into a finite number of grid cells. Each of these grid cells will hold the binary random value that corresponds to the location it covers. Based on the measurements data, this grid space will be filled with zeros and ones. If the laser ranger finder sensor detects an obstacle, the cell will be considered occupied and its value will be 1. Similarly, in the free spaces the cell be considered unoccupied and its value will be 0.

To find out the number of maps that can be generated out of grid cells, we'll pick the first two cells below and work out their combinations:

[image2]

The first combination is a map with two free spaces. Next, the second combination is a map with one free space on the left side and one obstacle on the right side.Proceeding, the second combination is a map with one free space on the left side and one obstacle on the right side. Next, when we flip the second map, we get the third combination. Finally, the fourth combination is a map with two obstacles. In conclusion, the total number of maps that can be formed out of these two grid cells is equal to four. To generalize, the number of maps that can be formed out of grid cells is equal to <a href="https://www.codecogs.com/eqnedit.php?latex=2^n" target="_blank"><img src="https://latex.codecogs.com/gif.latex?2^n" title="2^n" /></a> where _n_ is the number of cells.

If we imagine a 2D space with tens of thousands of grid cells the number of maps generated will be even larger!

### Computing the posterior

1st Approach:<a href="https://www.codecogs.com/eqnedit.php?latex=P(m|z_{1:t},&space;x_{1:t})" target="_blank"><img src="https://latex.codecogs.com/gif.latex?P(m|z_{1:t},&space;x_{1:t})" title="P(m|z_{1:t}, x_{1:t})" /></a>

We saw that maps have high dimensionallity so it will be too pricey in terms of computational memory to compute the posterior under this first approach.

2nd Approach:<a href="https://www.codecogs.com/eqnedit.php?latex=P(m_{i}|z_{1:t},&space;x_{1:t})" target="_blank"><img src="https://latex.codecogs.com/gif.latex?P(m_{i}|z_{1:t},&space;x_{1:t})" title="P(m_{i}|z_{1:t}, x_{1:t})" /></a>

A better approach to estimate the posterior map, is to decompose the problem into many separate problems. In each problem, we compute the posterior map <a href="https://www.codecogs.com/eqnedit.php?latex=m_i" target="_blank"><img src="https://latex.codecogs.com/gif.latex?m_i" title="m_i" /></a> at each instant.

 However, this approach still present drawbacks because we are computing the probability of each cell independently. Thus, we still need to find a different approach that addresses the dependencies between neighboring cells.

3rd Approach: <a href="https://www.codecogs.com/eqnedit.php?latex=\coprod_{i}P(m_i|&space;z_{1:t},&space;x_{1:t}&space;)" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\coprod_{i}P(m_i|&space;z_{1:t},&space;x_{1:t}&space;)" title="\coprod_{i}P(m_i| z_{1:t}, x_{1:t} )" /></a>

This third approach is the **best approach** to computing the posterior map by relating cells and overcoming the huge computational memory, is to estimate the map with the **product of marginals** or factorization.

### Filtering

By now, we have managed to represent the probability of grid cells using the factorization method (3rd Approach). Because of factorization, we are now solving a binary estimation problem in which grid cells hold a static state and do not change over time.

NOTE: Static refers to a state of a system that is not change during sensing.

The** Binary Bayes Filter** solves the static problem by taking the** log odds ratio of the belief**.

Log Odds Ratio - an alternate way of expressing probabilities, which simplifies the process of updating them with new evidence.

In a static state, the belief is now a function of the measurement only**. Depending on the measurement values reflected, the state of the grid cell is updated and this belief is known by the inverse measurement model

_Inverse Measurement Model_ - represents the binary state of gird cells with respect to measurements.

The Inverse Measurement Model is generally used when measurements are more complex than the binary static state.

For example, a mobile robot equipped with an RGB-D camera. The robot's mission is estimate if a door is open or closed. 
[image 3]

The field of measurements represented by the camera images is huge compared to a simple binary state of the door being either open or closed. In such a situation, it is always easier to use an **inverse sensor model** than a **forward sensor model**.

The Binary Bayes Filter will solve the inverse measurement model with the log odd ratio representation. To represent the belief in log odds ration of <a href="https://www.codecogs.com/eqnedit.php?latex=l_t" target="_blank"><img src="https://latex.codecogs.com/gif.latex?l_t" title="l_t" /></a>, the Binary Bayes Filter divides the belief by its negate and then take the logarithmic form of this expression. The advantage of using a log odds ratio representation is to avoid probability instabilities near 0 or 1. [image4]

### Binary Bayes Filter Algorithm

**Input**
The binary Bayes filter algorithm computes the log odds of the posterior belief denoted by<a href="https://www.codecogs.com/eqnedit.php?latex=l_t" target="_blank"><img src="https://latex.codecogs.com/gif.latex?l_t" title="l_t" /></a>. Initially, the filter takes the previous log odds ratio of the belief t-1 and the measurements <a href="https://www.codecogs.com/eqnedit.php?latex=z_t" target="_blank"><img src="https://latex.codecogs.com/gif.latex?z_t" title="z_t" /></a> as parameters.

**Computation**
Next, the filter computes the new posterior belief of the system, <a href="https://www.codecogs.com/eqnedit.php?latex=l_t" target="_blank"><img src="https://latex.codecogs.com/gif.latex?l_t" title="l_t" /></a>, by adding the previous belief <a href="https://www.codecogs.com/eqnedit.php?latex=l_{t-1}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?l_{t-1}" title="l_{t-1}" /></a> to the log odds ratio of the inverse measurement model <a href="https://www.codecogs.com/eqnedit.php?latex=\log\frac{p(x|z_{t})}{1-p(x|z_{t})}" target="_blank"><img src="https://latex.codecogs.com/gif.latex?\log\frac{p(x|z_{t})}{1-p(x|z_{t})}" title="\log\frac{p(x|z_{t})}{1-p(x|z_{t})}" /></a> and subtracting the prior probability state also known by initial belief.

The initial belief represents the initial state of the system before taking any sensor measurements into consideration.

Output
Finally, the algorithm returns the posterior belief of the system <a href="https://www.codecogs.com/eqnedit.php?latex=l_t" target="_blank"><img src="https://latex.codecogs.com/gif.latex?l_t" title="l_t" /></a>, and a new iteration cycle begins.