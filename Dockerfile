# DopplerTrack (IROS 2025) -- ROS 1 Noetic catkin package + point-IoU MOT evaluation.
#
# Build:
#   docker build --progress=plain -t osrr/12w2__dopplertrack:demo .
#
# Run the headless demo (default command):
#   docker run --rm --name osrr_dopplertrack osrr/12w2__dopplertrack:demo
#   -> generates a synthetic FMCW-LiDAR sequence (x,y,z,intensity,doppler,time .bin
#      frames, Aq format) with an ego vehicle and 4 moving objects, runs the paper's
#      publisher_node -> detector_node -> tracker_node pipeline (roslaunch), then the
#      repo's eval/eval.py point-based-IoU MOTA evaluation against the synthetic GT.
#      Ends with "[demo] RESULT: PASS|FAIL".
#   Options (env): ROS_MASTER_PORT (default 11384), DEMO_FRAMES (default 60),
#                  DEMO_MIN_MOTA (default 0.3).
#
# Run on the authors' real datasets (gated behind a Google Form, not included):
#   docker run --rm -it -v /path/to/data:/catkin_ws/src/dopplertrack/data \
#       osrr/12w2__dopplertrack:demo bash -lc \
#       'roscore -p 11384 & sleep 3; roslaunch -p 11384 dopplertrack dopplertarck_aq_car.launch'
#   then: cd /catkin_ws/src/dopplertrack/eval && python3 eval.py Aq-car
#
# No GPU needed (the method is learning-free and runs on CPU).

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential python3-pip python3-catkin-tools nlohmann-json3-dev \
        libgl1 libgomp1 libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Evaluation deps (eval/requirements.txt), pinned for Python 3.8 / old py-motmetrics fork.
# focal pip 20.0 cannot see the manylinux_2_27 open3d wheels -> upgrade pip first; open3d is
# installed --no-deps (only o3d.io.read_point_cloud is used; its deps would try to replace the
# distutils-installed PyYAML that ROS uses).
RUN python3 -m pip install --upgrade "pip<25" && python3 -m pip install "numpy==1.23.5" "pandas==1.5.3" "scipy==1.10.1" "xmltodict==0.13.0" \
        "opencv-python-headless==4.8.1.78" "shapely==2.0.6" \
        "dash==2.18.2" "werkzeug<3.1" "nbformat" "configargparse" "ipywidgets" "addict" "pillow" \
        "matplotlib" "scikit-learn" "tqdm" "pyquaternion" \
    && python3 -m pip install --no-deps "open3d==0.18.0" \
    && python3 -c "import open3d, cv2, shapely, pandas; print('open3d', open3d.__version__)"

COPY . /catkin_ws/src/dopplertrack
WORKDIR /catkin_ws

RUN . /opt/ros/noetic/setup.sh && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"

RUN chmod +x /catkin_ws/src/dopplertrack/docker/*.sh \
    && echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc

CMD ["/catkin_ws/src/dopplertrack/docker/run_demo.sh"]
