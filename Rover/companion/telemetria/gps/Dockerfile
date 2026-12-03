FROM rover-companion:mavros AS build
WORKDIR /tmp/rover-gps
COPY . .
RUN echo 'afe23701b776c1ac161ba1646e03bcfbff2e6ff817f371d80f22239fc1e5bb18  global_position.cpp' | sha256sum -c - && \
    patch global_position.cpp < best-gps.patch && sed -i 's/GlobalPositionPlugin/RoverGlobalPositionPlugin/g' global_position.cpp && \
    bash -c 'source /opt/ros/jazzy/setup.bash && cmake -S . -B build && cmake --build build -j1 && cmake --install build --prefix /tmp/plugin'
FROM rover-companion:mavros
COPY --from=build /tmp/plugin/lib/librover_global_position.so /opt/ros/jazzy/lib/
COPY register.py /tmp/register-rover-global.py
RUN python3 /tmp/register-rover-global.py && rm /tmp/register-rover-global.py
