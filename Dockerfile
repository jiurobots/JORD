# JORD place-recognition framework (Place_Recognition_Frame, executable jm_lcd) in ROS Noetic.
#
# jm_lcd runs one LiDAR place-recognition descriptor (SC, ISC, M2DP, Iris, CSSC, NDD, ESF,
# BoW3D, NDTMC) over a sequence of point clouds and writes "frame match distance" lines;
# scripts/PRLine.py turns them into precision/recall and max F1 against a loop ground truth.
#
# The JORD dataset itself is only on Baidu Netdisk (login needed to download), so the demo
# uses a freely downloadable substitute in the same on-disk layout as JORD: a 725-frame,
# 3 m-keyframe subset of the Boreas sequence boreas-2020-11-26-13-58 (public S3 bucket),
# reduced to 16 of the 128 Velodyne rings (JORD uses a VLP-16), with 4 m loop ground truth
# made the same way as scripts/JORD_getLoopGT.cpp.
#
# Build:
#   docker build --progress=plain -t osrr/jiurobots__jord:demo .
# Fetch the substitute data (about 3.7 GB downloaded, about 250 MB kept):
#   mkdir -p <data>
#   docker run --rm -u $(id -u):$(id -g) \
#       -v <data>:/data osrr/jiurobots__jord:demo python3 /opt/jord/docker/fetch_boreas_subset.py /data
# Run the demo (every descriptor on sequence "01", then PR / max F1, prints [demo] RESULT):
#   docker run --rm -v <data>:/data:ro \
#       --name osrr_jord osrr/jiurobots__jord:demo
#   (DESCRIPTORS="SC ISC" restricts the list; results are written to $JORD_RESULTS.)
# Real JORD data, if you have it: mount the folder that holds jord_pcd/<seq>/*.pcd at /data
# and the loop ground truth at /data/jord_gt/lcd_gt_<seq>.txt, and set SEQ=<seq>.

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403 Forbidden: use packages.ros.org
# with the current ROS signing key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        libboost-program-options-dev libopencv-dev python3-numpy python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

# Only the place-recognition package is built: its CMakeLists globs every *.cpp below it.
COPY Place_Recognition_Frame /catkin_ws/src/JM_LCD
RUN . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

COPY . /opt/jord
RUN chmod +x /opt/jord/docker/*.sh

# The sources hard-code their input and output folders; map them onto /data and $JORD_RESULTS.
ENV JORD_RESULTS=/results
RUN useradd -m -u 1000 jord \
    && mkdir -p /mnt/1t/dataset/JORD /home/jlurobot/catkin_ws/src/JM_LCD \
       /home/liaolizhou/Myproject_copy/data /results \
    && ln -s /data/jord_pcd /mnt/1t/dataset/JORD/jord_pcd \
    && ln -s /results /home/jlurobot/catkin_ws/src/JM_LCD/results \
    && chmod 1777 /results /home/liaolizhou/Myproject_copy/data

USER jord
WORKDIR /home/jord
CMD ["/opt/jord/docker/run_demo.sh"]
