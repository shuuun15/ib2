# package.xml だけを取り出す。コードを変えただけでは依存のインストールをやり直さないため
FROM ros:noetic AS manifests
COPY src /manifests
RUN find /manifests ! -type d ! -name package.xml -delete


# develop と competition に共通する依存
FROM ros:noetic AS base
COPY --from=manifests /manifests /tmp/manifests
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-pip \
 && rosdep update --include-eol-distros --rosdistro noetic \
 && rosdep install -y -r --from-paths /tmp/manifests --ignore-src --rosdistro noetic \
 && rm -rf /var/lib/apt/lists/* /tmp/manifests
# 画像の処理と経路の計算に使う。onnxruntime は古い pip では入らないので、先に pip を上げる
RUN python3 -m pip install --no-cache-dir pip==24.3.1 \
 && python3 -m pip install --no-cache-dir \
      numpy==1.24.4 scipy==1.10.1 opencv-python-headless==4.10.0.84 onnxruntime==1.19.2
# roslaunch のログをためずに docker logs へ出す
ENV PYTHONUNBUFFERED=1


# 開発用。src/ は compose.yaml でホストから共有する
FROM base AS develop
ARG DEV_UID=1000
ARG DEV_GID=1000
RUN groupadd -g "$DEV_GID" dev \
 && useradd -m -s /bin/bash -u "$DEV_UID" -g "$DEV_GID" dev \
 && mkdir -p /catkin_ws/src /catkin_ws/build /catkin_ws/devel \
 && chown -R dev:dev /catkin_ws \
 && printf '%s\n' \
      'source /opt/ros/noetic/setup.bash' \
      '[ -f /catkin_ws/devel/setup.bash ] && source /catkin_ws/devel/setup.bash' \
      >> /home/dev/.bashrc
USER dev
WORKDIR /catkin_ws


# 提出用。ソースをイメージに入れてビルドする
FROM base AS competition
ARG USER_PACKAGE=sample_tests
ARG USER_LAUNCH=simple_test.launch
ENV USER_PACKAGE=$USER_PACKAGE USER_LAUNCH=$USER_LAUNCH
COPY src /catkin_ws/src
RUN cd /catkin_ws && bash -c "source /opt/ros/noetic/setup.bash && catkin_make"
COPY docker/cmd.sh docker/fix_ros_hosts.py /usr/local/bin/
RUN chmod 755 /usr/local/bin/cmd.sh /usr/local/bin/fix_ros_hosts.py
CMD ["/usr/local/bin/cmd.sh"]
