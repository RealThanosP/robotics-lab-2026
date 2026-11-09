FROM osrf/ros:foxy-desktop

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

# Create a non-root user matching the host UID/GID so files created in container match host permissions
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME -s /bin/bash \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

# Automatically source ROS2 and shell completion in interactive bash terminals
RUN echo "source /opt/ros/foxy/setup.bash" >> /home/$USERNAME/.bashrc \
    && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /home/$USERNAME/.bashrc

ENV SHELL=/bin/bash
USER $USERNAME
