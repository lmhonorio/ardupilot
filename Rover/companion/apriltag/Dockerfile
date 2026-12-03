# Small update on top of the already installed ARM64 companion image.
FROM rover-companion:jazzy
WORKDIR /opt/rover/Rover
COPY python/common python/common
COPY python/docking_apriltag python/docking_apriltag
COPY python/mission_manager python/mission_manager
COPY companion/stack.py companion/stack.py
COPY companion/config/docking_apriltag.yaml companion/config/docking_apriltag.yaml
RUN python -m unittest discover -s python/docking_apriltag/tests -v
