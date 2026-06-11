# MIVINS

## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS**
Ubuntu:18.04/20.04
ROS2:galactic


### 1.2. **Ceres Solver**
version: 1.14
Follow [Ceres Installation](http://ceres-solver.org/installation.html).

### 1.3. **Opencv4**

```
cd <source dir>
git clone -b 4.2.0 https://github.com/opencv/opencv
git clone -b 4.2.0 https://github.com/opencv/opencv_contrib
cd opencv
cmake -H. -Bbuild -DCMAKE_BUILD_TYPE=Release -DOPENCV_EXTRA_MODULES_PATH=../opencv_contrib/modules
sudo make -Cbuild install -j4
```

### 1.4. **yaml-cpp**

```
git clone https://github.com/jbeder/yaml-cpp.git
mkdir build
cd build
cmake -DBUILD_SHARED_LIBS=ON ..
make
sudo make install
```

## 2. Build Mivins

### 2.1. **build mivins_core**
```
NOTE: the APP_TYPE should be ros1(default), ros2, raw, xr;
compile mivins_core:
cd ~/mivins/mivins_core/
mkdir build
cd build
cmake .. -DAPP_TYPE=ros2
make
make install
```

If your Docker image does not include a usable CUDA compiler, configure it explicitly as a CPU-only build:

```
cmake .. -DAPP_TYPE=ros2 -DMIVINS_ENABLE_CUDA=OFF
```

### 2.2. **build mivins_ros2**

```
cd ~/mivins/mivins_ros2/
colcon build --packages-up-to vins --merge-install
```

## 3. RUN

### 3.1. **run mivins_ros2**
miloc service is required in both mapping mode and localization mode.

mapping mode:
```cpp
cd ~/mivins/mivins_ros2/
source install/setup.bash  
ros2 launch vins dog_d430i_stereo_odometry_mapping.py    
```

localization mode:
```cpp
cd ~/mivins/mivins_ros2/
source install/setup.bash 
ros2 launch vins dog_d430i_stereo_odometry_localization.py
```

following mode:
```cpp
cd ~/mivins/mivins_ros2/
source install/setup.bash 
ros2 launch vins dog_d430i_stereo_odometry_following.py
```

lifecycle command:
```cpp
mapping lifecycle command:
ros2 lifecycle set /vinsmapping configure
ros2 lifecycle set /vinsmapping activate
ros2 service call /namespace/start_vins_mapping std_srvs/srv/SetBool "data: true"
ros2 service call /namespace/stop_vins_mapping cyberdog_visions_interfaces/srv/FinishMap "{finish: true, map_name: "map"}"  
ros2 lifecycle set /vinsmapping deactivate 
ros2 lifecycle set /vinsmapping cleanup 

mapping lifecycle command:
ros2 lifecycle set /vinslocalization configure
ros2 lifecycle set /vinslocalization activate
ros2 lifecycle set /vinslocalization deactivate 
ros2 lifecycle set /vinslocalization cleanup 

following mode command:
ros2 lifecycle set /vinsfollowing configure
ros2 lifecycle set /vinsfollowing activate
ros2 lifecycle set /vinsfollowing deactivate 
ros2 lifecycle set /vinsfollowing cleanup 
```
