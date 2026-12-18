FROM ros:jazzy-ros-base
RUN printf '%s\n' \
    'deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] https://archive.ubuntu.com/ubuntu noble main' \
    'deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] https://archive.ubuntu.com/ubuntu noble-updates main' >/tmp/rover-ubuntu.list \
 && apt-get -o Dir::Etc::sourcelist=/tmp/rover-ubuntu.list -o Dir::Etc::sourceparts=- update \
 && apt-get -o Dir::Etc::sourcelist=/tmp/rover-ubuntu.list -o Dir::Etc::sourceparts=- -y --no-install-recommends install chrony \
 && rm -rf /var/lib/apt/lists/* /tmp/rover-ubuntu.list
COPY chrony.conf /etc/chrony/rover.conf
USER _chrony
ENTRYPOINT ["/usr/sbin/chronyd", "-U", "-x", "-d", "-f", "/etc/chrony/rover.conf"]
