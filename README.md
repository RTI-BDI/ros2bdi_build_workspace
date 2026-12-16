
# A docker-based build environment for ROS2BDI, including personalized ros2_planning_system.

This repository can be used to setup a building and runnning environment based on docker.

## Browser streaming (headless Webots)

After initializing the submodules, build the image with `make docker-build` and
build the PlanSys2 and ROS2-BDI workspaces using the instructions below. Then
start the world and agents in one container:

```sh
make run-all-stream
```

Open `http://bears2.disi.unitn.it:1235/index.html` from a browser that can
reach this machine. The viewer fills in the WebSocket address automatically;
select W3D and click Connect. The browser also needs access to Cyberbotics and
GitHub for viewer resources and world textures. Alternatively, start only the
world with `make run-world-stream`, then use `make run-carrier_a`,
`make run-carrier_b`, `make run-carrier_c`, and `make run-gripper_a` in
separate terminals.

Set `STREAM_PORT` to choose another port, or set `STREAM_HOST` to change the
printed address. Machine-specific defaults can be placed in the ignored
`local.mk` file. This HTTP/WebSocket endpoint has no authentication or TLS:
restrict access to trusted networks or use a secure tunnel. The existing
`run-world` and `run-all` targets retain the external Webots workflow.

For the browser control panel, run `make stream-dashboard` on the Docker host
and open `http://bears2.disi.unitn.it:1236/`. It displays recent container
logs and allows starting, stopping, and restarting the demo. This dashboard
has **no authentication or TLS**: anyone who can reach it can control the
demo and read its logs. Run it only on a trusted network. Override its port
with `DASHBOARD_PORT`, and use the same `STREAM_PORT` as the demo.

### Standalone runtime image

The separate multi-stage image compiles the offline workspace without
`--symlink-install` and copies its installed packages into a smaller runtime
image. Initialize the ROS2-BDI and PlanSys2 submodules first, and build the
development builder image with `make docker-build`. Then run:

```sh
make runtime-build
make runtime-dashboard
```

Open the dashboard on port 1236 and use **Avvia** to start the runtime
container. Stop the development dashboard first if it already uses that
port; stop the development demo if it already uses port 1235. Alternatively,
set `DASHBOARD_PORT` and `STREAM_PORT` to free ports. The runtime dashboard has
the same security limitations as the development dashboard: it is public,
unauthenticated, and can control the demo.

To run without the dashboard:

```sh
docker run --rm --name ros2bdi-runtime --shm-size=2g -p 1235:1235 ros2bdi-runtime:dev
```

The image includes Webots, ROS runtime dependencies, and the offline BDI
packages. The image build depends on the local `ros2bdi-build-env` image and
the checked-out submodule contents, so build it again after changing either.
The image size does not represent its running memory requirement.
The current runtime is experimental: the official ROS base and ROS package
dependencies still install development tools, including gcc and colcon. It
does not yet meet the goal of a development-tool-free production image.

Git submodule is used to reference external repositories https://github.com/RTI-BDI/ROS2-BDI and https://github.com/RTI-BDI/ros2_planning_system.

Code building can be done on docker, while changes to source code should be done on local machine and then committed directly to the referenced source repositories.

Here are the basics steps to getting started:

0. Initialize submodule repositories:
    ```console
    git submodule init
    git submodule update
    ```

1. Build docker image for developing environment:
    ```console
    sudo make docker-buid
    ```

2. Run developing environment:
    ```console
    make docker-login
    ```

3. Build PlanSys2 and ROS2BDI within docker:
    ```console
    root@ros2bdi-build-env: ~/plansys2_ws ./build.sh
    root@ros2bdi-build-env: ~/ros2bdi_ws ./build.sh
    ```

5. Configure Webots to run locally:
    
    We will run webots on host machine (while ros2bdi and plansys2 are running on docker).
    To do so, Webots 2023_b needs to be installed and webots local simulation python server should be listening on port 2000:

    On LINUX
    ```console
    make webots-linux
    ```

    On macOS, because docker is executed as a VM, network is isolated. So we need to forward request from docker VM to host machine. The forward proxy services 2000 and 1234 allow the local simulation server to connect to the Webots simulator. On Linux and Windows, these two proxy services are not needed.
    ```console
    make webots-mac
    ```

6. Manually run nodes:

    Type `make` to get list of commands:

    ```console
    $ make
    Webots executes natively on host machine, be sure to run webots server.
    On mac, docker runs on VM, be sure to run forwarding services from VM to host network. Forwarding services NOT running

    docker-login                   Login to the container. If the container is already running, login into existing one.
    docker-build                   Build the docker ros2bdi-build-env image.
    run-world                      Login and run world.
    run-carrier_a                  Login and run carrier_a.
    run-carrier_b                  Login and run carrier_b.
    run-carrier_c                  Login and run carrier_c.
    run-gripper_a                  Login and run gripper_a.
    run-all                        Login and run all.
    webots-mac                     Run local simulation server for Webots on mac.
    webots-linux                   Run local simulation server for Webots on linux.
    ```

    For example, to run world:
    ```console
    make run-world
    ```
    
    Or specify the command to run in the docker after `make doker-login`:
    ```console
    make doker-login ros2 launch webots_ros2_simulations blocks_world.launch.py
    ```

6. Alternatively, with ***docker compose***:

    ```console
    sudo docker compose up
    ```
    
    Or run selected services one-by-one manually:
    ```console
    sudo docker compose blocks_world
    sudo docker compose carrier_a
    sudo docker compose carrier_b
    sudo docker compose carrier_c
    sudo docker compose gripper_a
    ```
