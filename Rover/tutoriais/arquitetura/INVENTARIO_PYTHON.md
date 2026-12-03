# Inventário dos arquivos Python próprios do Rover

Levantamento em 16/11/2026. Complementa [o relatório funcional](RELATORIO_ATUAL.md).

Exclui backups, dependências baixadas, ambientes virtuais e arquivos de build ignorados pelo levantamento. Inclui testes e launch files. A descrição abaixo reproduz a primeira linha da documentação do arquivo; nomes de funções/classes são extraídos da AST e não comprovam execução ou validação.

| Arquivo | Descrição declarada / elementos principais |
| --- | --- |
| [companion/check_local.py](../../companion/check_local.py) | Refuse a second controller/SLAM instance before starting the companion. |
| [companion/health.py](../../companion/health.py) | Small container health check; detailed operational state stays on ROS status. |
| [companion/mavlink_relay.py](../../companion/mavlink_relay.py) | Reuse a local MAVProxy --out while moving its consumers to another host. Elementos: main. |
| [companion/mission_remote.py](../../companion/mission_remote.py) | Copy a local mission to the companion, then call its ROS service from this PC. Elementos: main. |
| [companion/network_probe.py](../../companion/network_probe.py) | Read-only delivery/age check, callable on the Raspberry or this PC. Elementos: receive. |
| [companion/stack.py](../../companion/stack.py) | One owner for MAVProxy, LIO, mapping and mission management in the companion. Elementos: wait_sensors, commands, main. |
| [companion/tests/image_smoke.py](../../companion/tests/image_smoke.py) | Run inside the image: native ROS types, MAVLink and QR decoder availability. |
| [companion/tests/large_cloud_transport.py](../../companion/tests/large_cloud_transport.py) | Two independent ROS participants: verify full-size cloud transport in Docker. |
| [companion/tests/map_retention.py](../../companion/tests/map_retention.py) | ROS integration: delayed scans invalidate docking, not the persistent map. Elementos: main. |
| [companion/tests/simulation_adapter.py](../../companion/tests/simulation_adapter.py) | Native adapter contract: XYZ/order, range filtering, padding and exact time. Elementos: receive. |
| [companion/tests/time_probe.py](../../companion/tests/time_probe.py) | Read-only TIMESYNC/ROS clock comparison over an unused MAVProxy output. |
| [companion/tests/validate_mission.py](../../companion/tests/validate_mission.py) | Observe a requested simulation cycle; all control requests go through ROS services. Elementos: status, pose. |
| [mid360/configurar_eth0.py](../../mid360/configurar_eth0.py) | Configura eth0 persistente para LiDAR direto (Ubuntu/Netplan/networkd). Elementos: addresses, configuration, read_netplan, generate, validate_merge, check_routes, main. |
| [mid360/descobrir.py](../../mid360/descobrir.py) | Observe ARP/Livox UDP e, opcionalmente, consulte a sub-rede por ARP. Elementos: main. |
| [mid360/enviar.py](../../mid360/enviar.py) | Transporta mensagens ROS serializadas por stdout/SSH; nao converte pontos. Elementos: main. |
| [mid360/fast_lio_local/enviar_teste.py](../../mid360/fast_lio_local/enviar_teste.py) | FIFO exclusivo do ensaio LIO: nenhuma substituicao silenciosa de mensagens. Elementos: main. |
| [mid360/fast_lio_local/executar.py](../../mid360/fast_lio_local/executar.py) | Sem docstring de módulo. Elementos: main. |
| [mid360/fast_lio_local/receber_teste.py](../../mid360/fast_lio_local/receber_teste.py) | Sem docstring de módulo. Elementos: main. |
| [mid360/fast_lio_local/verificar.py](../../mid360/fast_lio_local/verificar.py) | Observa o ensaio isolado; nao comanda o sensor nem o rover. Elementos: main. |
| [mid360/fast_lio_raspberry/enviar_resultados.py](../../mid360/fast_lio_raspberry/enviar_resultados.py) | Only visualization outputs cross SSH. Estimator inputs remain on the Pi. Elementos: main. |
| [mid360/fast_lio_raspberry/mapa_pc.py](../../mid360/fast_lio_raspberry/mapa_pc.py) | Bounded visualization map of registered XYZ; no localization on the PC. Elementos: MapView. |
| [mid360/fast_lio_raspberry/receber_resultados.py](../../mid360/fast_lio_raspberry/receber_resultados.py) | Recebe CDR via SSH e republica no computador; sem alterar coordenadas/tempo. Elementos: main. |
| [mid360/fast_lio_raspberry/verificar.py](../../mid360/fast_lio_raspberry/verificar.py) | Observa o ensaio isolado; nao comanda o sensor nem o rover. Elementos: main. |
| [mid360/fast_lio_raspberry/visualizar.py](../../mid360/fast_lio_raspberry/visualizar.py) | Runs only the SSH result receiver and RViz, independently of the Pi estimator. Elementos: main. |
| [mid360/receber.py](../../mid360/receber.py) | Recebe CDR via SSH e republica no computador; sem alterar coordenadas/tempo. Elementos: main. |
| [mid360/rede.py](../../mid360/rede.py) | Endereco secundario temporario na Ethernet da Pi; sem trocar rota padrao. Elementos: main. |
| [mid360/test_configurar_eth0.py](../../mid360/test_configurar_eth0.py) | Testes sem acesso ao LiDAR e sem alterar a rede do computador. Elementos: NetworkTests. |
| [mid360/testar.py](../../mid360/testar.py) | Valida PointCloud2 e IMU fisicas no dominio 21, sem comandos ao rover. Elementos: main. |
| [mqtt/testar.py](../../mqtt/testar.py) | Teste MQTT 3.1.1 real, sem dependencias; nao envia comandos ao rover. Elementos: string, send, exact, receive, connect, main. |
| [python/camera/read_ros_camera.py](../../python/camera/read_ros_camera.py) | View the ROS Argo rover cameras using ROS 2 Jazzy and Python 3.12. Elementos: arguments, main. |
| [python/common/__init__.py](../../python/common/__init__.py) | Shared sensor utilities for Rover Python programs. |
| [python/common/cloud3d.py](../../python/common/cloud3d.py) | 3D geometry shared by the simulated MID360, map and docking. No ROS imports. Elementos: corrected_mid360, rotation_xyzw, checked_pose, voxel_points, LocalCloud. |
| [python/common/docking_camera.py](../../python/common/docking_camera.py) | ROS 2 camera input shared by QR docking and read-only diagnostics. Elementos: add_camera_arguments, validate_pair, DockingCamera, diagnose. |
| [python/common/docking_stations.py](../../python/common/docking_stations.py) | Shared GPS approach-axis registry for QR and LiDAR docking (no ROS I/O). Elementos: distance_and_bearing, destination, load_stations, select_station, nearest_station, visual_station, main. |
| [python/common/hardware.py](../../python/common/hardware.py) | Explicit calibration for companion hardware; simulator defaults remain isolated. Elementos: calibration, base_to_imu. |
| [python/common/qr_detector.py](../../python/common/qr_detector.py) | Decode small rendered QR codes without changing the camera calibration. Elementos: QRDetector. |
| [python/common/ros2_runtime.py](../../python/common/ros2_runtime.py) | ROS 2 I/O for synchronous MAVProxy controllers. Elementos: init_node, node, seconds, nanoseconds, now, age, stamp_from_seconds, Duration, get_param, is_shutdown, signal_shutdown, sensor_qos, Subscriber, Publisher, get_published_topics, _log, logwarn_throttle, loginfo_throttle, logerr, JointFeedback. |
| [python/common/ros_cloud.py](../../python/common/ros_cloud.py) | Read ROS PointCloud/PointCloud2 and project valid obstacle returns to 2D. Elementos: cloud_xyz, subscribe_cloud, project_scan. |
| [python/docking/aguardar_docking.py](../../python/docking/aguardar_docking.py) | Espera GUIDED e proximidade da estacao do cenario SEParnaiba (SITL). Elementos: distance_m, trigger_state, monitorar. |
| [python/docking/busca_qr.py](../../python/docking/busca_qr.py) | Busca da estacao e aproximacao limitada para recuperar a leitura do QR. Elementos: direcao_estacao, yaw_rate_para_estacao, AproximacaoBusca. |
| [python/docking/controle_saida.py](../../python/docking/controle_saida.py) | Geometria da saida visual de re e do giro, independente de ROS. Elementos: clamp, alinhamento, validar_inicio, recuo, Giro180. |
| [python/docking/entrar_container.py](../../python/docking/entrar_container.py) | Docking visual experimental para a simulacao: QR -> MAVProxy -> GUIDED. Elementos: QRPerdido, taxa_busca, clamp, concluir_desarmando, main. |
| [python/docking/observar_qr.py](../../python/docking/observar_qr.py) | Read-only QR detection for the simulated docking station. Elementos: estimate, main. |
| [python/docking/pose_tracker.py](../../python/docking/pose_tracker.py) | Temporal validation of the fixed docking wall, independent of transport. Elementos: wrap, PosePending, PoseTracker. |
| [python/docking/qr_refinement.py](../../python/docking/qr_refinement.py) | Subpixel registration of the decoded station QR texture (not just 4 corners). Elementos: QRRefiner. |
| [python/docking/relative_pose.py](../../python/docking/relative_pose.py) | Upright QR pose with measured pan/tilt, for the vertical docking wall. Elementos: camera_transform, project_marker, solve. |
| [python/docking/sair_container.py](../../python/docking/sair_container.py) | SITL: recua 2 m usando o QR e gira 180 graus pelo MAVProxy. Elementos: setpoint, aguardar_parada, main. |
| [python/docking/visual_alignment.py](../../python/docking/visual_alignment.py) | QR-guided docking with turn/translate separation for the skid-steer rover. Elementos: clamp, pivot_rate, distancia_frenagem, deve_frear, VisualAlignment. |
| [python/docking/volta_e_docking.py](../../python/docking/volta_e_docking.py) | Simulacao: missao AUTO de volta e posterior entrada visual GUIDED. Elementos: read_wpl, main. |
| [python/docking_lidar/alinhamento.py](../../python/docking_lidar/alinhamento.py) | Controle LiDAR preservado antes da revisao visual de 09/11/2026. Elementos: clamp, pivot_rate, distancia_frenagem, deve_frear, VisualAlignment. |
| [python/docking_lidar/analisar_nuvem.py](../../python/docking_lidar/analisar_nuvem.py) | Analisa uma nuvem MID360 com semente manual; nunca envia comandos MAVLink. |
| [python/docking_lidar/entrar_lidar.py](../../python/docking_lidar/entrar_lidar.py) | Sem docstring de módulo. |
| [python/docking_lidar/geometria.py](../../python/docking_lidar/geometria.py) | Fit the finite 3D surfaces of the open 1 m container in rover FLU axes. Elementos: pontos_3d, pontos_paredes, local, superficies, estimar. |
| [python/docking_lidar/movimentos.py](../../python/docking_lidar/movimentos.py) | Controle experimental no Gazebo por geometria MID360, sem camera/QR. Elementos: setpoint, drain, check_guided, parar, estacao, pose_confirmada, movimento. |
| [python/docking_lidar/referencia.py](../../python/docking_lidar/referencia.py) | Semente de associacao: localizacao final e ajustada a nuvem MID360. Elementos: prior_estacao, recuo_lio. |
| [python/docking_lidar/sair_lidar.py](../../python/docking_lidar/sair_lidar.py) | Sem docstring de módulo. |
| [python/docking_lidar/sensores.py](../../python/docking_lidar/sensores.py) | Assinatura MID360 e FAST-LIO; sem camera e sem mudanca de missao. Elementos: Sensores. |
| [python/lidar/read_ros_lidar.py](../../python/lidar/read_ros_lidar.py) | Read and display the simulated MID360 ROS cloud; never commands the rover. Elementos: main. |
| [python/lidar/view_lidar.py](../../python/lidar/view_lidar.py) | View the XYZ cloud already saved by read_sensors.py; no vehicle commands. Elementos: load_cloud, main. |
| [python/mission_manager/__init__.py](../../python/mission_manager/__init__.py) | Mission/docking coordination; transport and motion are separate from policy. |
| [python/mission_manager/charging.py](../../python/mission_manager/charging.py) | Update SITL's own primary battery estimator; never forge telemetry packets. Elementos: SITLCharger. |
| [python/mission_manager/clock_sync.py](../../python/mission_manager/clock_sync.py) | Map autopilot boot timestamps to ROS time with matched MAVLink TIMESYNC replies. Elementos: BootClock. |
| [python/mission_manager/files.py](../../python/mission_manager/files.py) | Strict mission import and MAVLink readback comparison; no vehicle side effects. Elementos: load_mission, verify_readback. |
| [python/mission_manager/geometry.py](../../python/mission_manager/geometry.py) | Common station frame, vehicle envelope and conservative sensor fusion. Elementos: Envelope, fuse, obstacle_in_sweep, reposition_route, acquisition_heading. |
| [python/mission_manager/geometry_worker.py](../../python/mission_manager/geometry_worker.py) | CPU-only worker: no ROS node, MAVLink connection or actuator commands. Elementos: fit_and_sweep. |
| [python/mission_manager/manager.py](../../python/mission_manager/manager.py) | ROS 2 Mission Manager: one MAVProxy owner, LiDAR docking, optional QR, SITL charge. Elementos: RequestRejected, ManagedLink, Manager, main. |
| [python/mission_manager/mission.py](../../python/mission_manager/mission.py) | Bind an application docking request to an exact downloaded mission. Elementos: canonical, fingerprint, validate, bind, requested. |
| [python/mission_manager/motion.py](../../python/mission_manager/motion.py) | Reusable bounded docking operations; no missions or background MAVLink owner. Elementos: Motion. |
| [python/mission_manager/perception.py](../../python/mission_manager/perception.py) | Asynchronous LiDAR fitting and optional calibrated QR observations. Elementos: Perception. |
| [python/mission_manager/policy.py](../../python/mission_manager/policy.py) | Pure operational state machine and explicitly simulated battery. Elementos: State, Machine, Battery. |
| [python/mission_manager/start_mission.py](../../python/mission_manager/start_mission.py) | Submit a mission file to the running manager; the manager owns MAVLink. Elementos: main. |
| [python/missions/analysis.py](../../python/missions/analysis.py) | Tracking metrics and bounded response-based tuning, independent of transport. Elementos: finite_pid, rmse, segment_distance, summarize, improves, stage_improves, propose. |
| [python/missions/geometry.py](../../python/missions/geometry.py) | Mission geometry in local north/east metres. No vehicle connection. Elementos: gps_offset, local_position, make_plan, write_wpl, write_qgc_plan. |
| [python/missions/mavproxy_link.py](../../python/missions/mavproxy_link.py) | MAVLink transactions through a MAVProxy --out UDP endpoint, never serial/TCP. Elementos: json_safe, Link. |
| [python/missions/plot_report.py](../../python/missions/plot_report.py) | Sem docstring de módulo. |
| [python/missions/report.py](../../python/missions/report.py) | Standalone HTML report and optional matplotlib plots; no network requests. Elementos: render_report. |
| [python/missions/run.py](../../python/missions/run.py) | Circle + circumscribed square, measured and tuned through MAVProxy UDP. Elementos: navigation_params, save_json, save_params, save_trial_rows, load_trial_rows, mission_finished, execute_trial, write_csv, parse_args, main. |
| [python/missions/tests/test_mission.py](../../python/missions/tests/test_mission.py) | Sem docstring de módulo. Elementos: NavigationArgumentTests, GeometryTests, TuningTests, ProtocolTests. |
| [python/obstacle_avoidance/manager.py](../../python/obstacle_avoidance/manager.py) | Own only these two ROS nodes and terminate both if either exits. Elementos: stop. |
| [python/obstacle_avoidance/mavlink_bridge.py](../../python/obstacle_avoidance/mavlink_bridge.py) | Forward fresh sector distances to ArduPilot through a dedicated MAVProxy UDP output. Elementos: main. |
| [python/obstacle_avoidance/processor.py](../../python/obstacle_avoidance/processor.py) | Publish nearest returns as 72-bin ROS LaserScan, without guessing clear space. Elementos: main. |
| [python/obstacle_avoidance/projection.py](../../python/obstacle_avoidance/projection.py) | Projection of a MID360 cloud in aligned ROS FLU coordinates; unknown is NaN. Elementos: project, mav_distances. |
| [python/simulation/generate_qr.py](../../python/simulation/generate_qr.py) | Regenerate the wall texture using the OpenCV already installed in Python 3.8. |
| [python/simulation/prepare_ros_argo_lua.py](../../python/simulation/prepare_ros_argo_lua.py) | Prepare an isolated SITL directory; accepts QGC exports or NAME VALUE files. Elementos: read_parameters, prepare. |
| [python/simulation/read_sensors.py](../../python/simulation/read_sensors.py) | Read the Classic camera and 3D ray sensor with NumPy/OpenCV, without ROS. Elementos: read_exact, decode_camera, decode_lidar, decode_qr, main. |
| [python/simulation/ros2/clock_bridge.py](../../python/simulation/ros2/clock_bridge.py) | Publish exact Gazebo simulation timestamps at a bounded ROS clock rate. Elementos: ClockGate, main. |
| [python/simulation/ros2/patch_fast_lio.py](../../python/simulation/ros2/patch_fast_lio.py) | Apply the explicit Jazzy transport fix to the pinned ROS 2 FAST-LIO port. |
| [python/simulation/ros2/prepare_assets.py](../../python/simulation/ros2/prepare_assets.py) | Convert the local Argo assets to Harmonic without editing the ROS 1 sources. Elementos: element, set_text, write, copy_assets, convert_robot, convert_world, main. |
| [python/simulation/ros2/prepare_sitl.py](../../python/simulation/ros2/prepare_sitl.py) | Isolate Harmonic EEPROM/logs, retaining the user's parameter file and Lua. Elementos: main. |
| [python/simulation/ros2/validate_stack.py](../../python/simulation/ros2/validate_stack.py) | Start an isolated stationary stack and require real sensor/SLAM outputs. Elementos: main. |
| [python/slam/fast_lio/install_fast_lio.py](../../python/slam/fast_lio/install_fast_lio.py) | ROS 2 installer entrypoint. System packages require the reviewed sudo installer. |
| [python/slam/fast_lio/run_fast_lio.py](../../python/slam/fast_lio/run_fast_lio.py) | Run official FAST-LIO2 on the Gazebo MID360 and forward its pose to Lua. Elementos: rotation, pose_payload, main. |
| [python/slam/glim/install_glim.py](../../python/slam/glim/install_glim.py) | ROS 2 installer entrypoint. System packages require the reviewed sudo installer. |
| [python/slam/glim/run_glim.py](../../python/slam/glim/run_glim.py) | GLIM CPU/ROS 2 for the Gazebo MID360; no MAVLink or vehicle commands. Elementos: read_config, prepare_config, make_cloud, main. |
| [python/slam/install_backend.py](../../python/slam/install_backend.py) | ROS 2 installer entrypoint. System packages require the reviewed sudo installer. |
| [python/slam/map_io.py](../../python/slam/map_io.py) | Export OccupancyGrid as the PGM/YAML pair understood by ROS map_server. Elementos: occupancy_image, save_map. |
| [python/slam/slam_mid360_2d.py](../../python/slam/slam_mid360_2d.py) | ROS 2: MID360 height slice + FAST-LIO continuous TF -> slam_toolbox 2D. Elementos: main. |
| [python/slam/slam_mid360_3d.py](../../python/slam/slam_mid360_3d.py) | FAST-LIO 3D voxel map and recent, motion-compensated cloud for docking. Elementos: main. |
| [python/tests/smoke_docking_ros2.py](../../python/tests/smoke_docking_ros2.py) | Isolated real DDS test of docking camera, joints and calibration changes. Elementos: main. |
| [python/tests/smoke_ros2_io.py](../../python/tests/smoke_ros2_io.py) | Real DDS/QoS/clock smoke test. No simulated or physical vehicle commands. |
| [python/tests/test_ativacao_docking.py](../../python/tests/test_ativacao_docking.py) | Validacao da ativacao sem enviar comandos a um veiculo. Elementos: Ativacao. |
| [python/tests/test_busca_qr.py](../../python/tests/test_busca_qr.py) | Sem docstring de módulo. Elementos: BuscaQR. |
| [python/tests/test_busca_qr_aproximacao.py](../../python/tests/test_busca_qr_aproximacao.py) | Short undecoded-QR approach must remain bounded and stop on lost inputs. Elementos: ApproachTests. |
| [python/tests/test_busca_qr_controle.py](../../python/tests/test_busca_qr_controle.py) | Sem docstring de módulo. Elementos: BuscaControle. |
| [python/tests/test_clock_bridge.py](../../python/tests/test_clock_bridge.py) | Clock decimation must preserve pauses and simulation resets. Elementos: ClockBridge. |
| [python/tests/test_cloud3d.py](../../python/tests/test_cloud3d.py) | Sem docstring de módulo. Elementos: Cloud3DTests. |
| [python/tests/test_companion_profiles.py](../../python/tests/test_companion_profiles.py) | Profile boundaries: physical hardware must not inherit SITL-only behavior. Elementos: Profiles. |
| [python/tests/test_docking_camera_ros2.py](../../python/tests/test_docking_camera_ros2.py) | Do not compute QR pose with old calibration or stale ROS 2 sensor data. Elementos: CameraTests. |
| [python/tests/test_docking_desarmar.py](../../python/tests/test_docking_desarmar.py) | Desarmamento so e solicitado apos HOLD e parada confirmada. Elementos: LinkFake, Desarmar. |
| [python/tests/test_docking_geometry3d.py](../../python/tests/test_docking_geometry3d.py) | Sem docstring de módulo. Elementos: surfaces, Geometry3D. |
| [python/tests/test_docking_lidar.py](../../python/tests/test_docking_lidar.py) | Sem docstring de módulo. Elementos: nuvem, LidarDock. |
| [python/tests/test_docking_lidar_freshness.py](../../python/tests/test_docking_lidar_freshness.py) | A ROS topic may remain registered after gzserver dies. Elementos: Freshness. |
| [python/tests/test_docking_lidar_odom.py](../../python/tests/test_docking_lidar_odom.py) | Sem docstring de módulo. Elementos: odom, TestOdom. |
| [python/tests/test_docking_pose.py](../../python/tests/test_docking_pose.py) | Sem docstring de módulo. Elementos: DockPoseTests. |
| [python/tests/test_docking_stations.py](../../python/tests/test_docking_stations.py) | Station axes must preserve physical doorway distances and controller frames. Elementos: StationsTests. |
| [python/tests/test_exit_reverse_only.py](../../python/tests/test_exit_reverse_only.py) | Exercise Motion.exit with synthetic measurements, without moving a vehicle. Elementos: ReverseExitTests. |
| [python/tests/test_fast_lio_bridge.py](../../python/tests/test_fast_lio_bridge.py) | Sem docstring de módulo. Elementos: FastLioBridgeTests. |
| [python/tests/test_geometry_worker.py](../../python/tests/test_geometry_worker.py) | The spawned geometry worker preserves measurements and rejects missing walls. Elementos: GeometryWorker. |
| [python/tests/test_glim_adapter.py](../../python/tests/test_glim_adapter.py) | Check the simulator/GLIM contract, especially frame and point timing. Elementos: GlimAdapterTests. |
| [python/tests/test_lidar_projection.py](../../python/tests/test_lidar_projection.py) | Sem docstring de módulo. Elementos: ProjectionTests. |
| [python/tests/test_mission_clock.py](../../python/tests/test_mission_clock.py) | Sem docstring de módulo. Elementos: ClockTests. |
| [python/tests/test_mission_download_retry.py](../../python/tests/test_mission_download_retry.py) | A lost UDP mission count must retry, never invent an empty mission. Elementos: MissionDownload. |
| [python/tests/test_mission_files.py](../../python/tests/test_mission_files.py) | File-start regressions: protocol, automatic binding, charge and exit ordering. Elementos: wpl, FileTests, FileStartTests, ExitFreshnessTests. |
| [python/tests/test_mission_manager.py](../../python/tests/test_mission_manager.py) | Deterministic policy, perception and orchestration regressions (no vehicle). Elementos: pose, mission, FusionTests, GeometryTests, PerceptionSourceTests, MissionTests, BatteryTests, StateTests, FakeLink, RuntimeTests. |
| [python/tests/test_native_charge.py](../../python/tests/test_native_charge.py) | Sem docstring de módulo. Elementos: NativeChargeTests. |
| [python/tests/test_obstacle_projection.py](../../python/tests/test_obstacle_projection.py) | Sem docstring de módulo. Elementos: ProjectionTests. |
| [python/tests/test_pose_tracker.py](../../python/tests/test_pose_tracker.py) | Sem docstring de módulo. Elementos: raw, TrackingTests. |
| [python/tests/test_qr_detector.py](../../python/tests/test_qr_detector.py) | Regression: the visible 32 px QR from Harmonic could not be decoded directly. Elementos: QRTests. |
| [python/tests/test_qr_refinement.py](../../python/tests/test_qr_refinement.py) | Dense QR registration must correct corners without accepting another pattern. Elementos: RefinementTests. |
| [python/tests/test_ros2_migration.py](../../python/tests/test_ros2_migration.py) | Transport-independent checks for ROS 2 docking timestamps and asset conversion. Elementos: MigrationTests. |
| [python/tests/test_ros_argo_lua.py](../../python/tests/test_ros_argo_lua.py) | Sem docstring de módulo. Elementos: ParameterPreparationTests. |
| [python/tests/test_saida_docking.py](../../python/tests/test_saida_docking.py) | Sem docstring de módulo. Elementos: Saida. |
| [python/tests/test_visual_alignment.py](../../python/tests/test_visual_alignment.py) | Ensaio geometrico simplificado, sem substituir teste no Gazebo. Elementos: VisualAlignmentTest. |
| [python/tests/test_voxel_equivalence.py](../../python/tests/test_voxel_equivalence.py) | Sem docstring de módulo. Elementos: Voxels. |
| [python/tests/validate_docking_series.py](../../python/tests/validate_docking_series.py) | Explicit SITL/Gazebo docking trials; never run by unittest discovery. Elementos: main. |
| [python/tests/validate_mission_manager_sitl.py](../../python/tests/validate_mission_manager_sitl.py) | Explicit integration trial. --execute is required; saves mission backup. Elementos: main. |
| [python/tests/validate_ros_slam.py](../../python/tests/validate_ros_slam.py) | ROS 2 integration entry point; run in the isolated validation container. |
| [ros2/launch/mavros.launch.py](../../ros2/launch/mavros.launch.py) | MAVROS with the same simulation clock as the sensors and SLAM. Elementos: generate_launch_description. |
| [ros2/launch/simulation.launch.py](../../ros2/launch/simulation.launch.py) | Harmonic world, sensor bridges and measured transforms; no arming/missions. Elementos: start, generate_launch_description. |
| [ros2/src/rover_argo_gazebo/launch/multi_rover_argo.launch.py](../../ros2/src/rover_argo_gazebo/launch/multi_rover_argo.launch.py) | ROS 2 counterpart of multi_rover_argo.launch. Elementos: generate_launch_description. |
| [tutoriais/gerar_cheat_sheet.py](../../tutoriais/gerar_cheat_sheet.py) | Render CHEAT_SHEET.md to a selectable, paginated PDF. Requires reportlab. Elementos: inline, Commands, page, main. |

Total: **141 arquivos**.
