# Rc-Datei der UUV-Shell: nur ROS 2 Jazzy + dieses Projekt
export UUV_ROOT="$HOME/uuv_research"
[ -f /usr/share/bash-completion/bash_completion ] && . /usr/share/bash-completion/bash_completion
. /opt/ros/jazzy/setup.bash
[ -f "$UUV_ROOT/.venv/bin/activate" ] && . "$UUV_ROOT/.venv/bin/activate"
[ -f "$UUV_ROOT/ros2_ws/install/setup.bash" ] && . "$UUV_ROOT/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=42
export PS1='\[\e[1;36m\](uuv)\[\e[0m\] \w \$ '
uuv_build() { ( cd "$UUV_ROOT/ros2_ws" && colcon build --symlink-install "$@" ) && . "$UUV_ROOT/ros2_ws/install/setup.bash"; }
