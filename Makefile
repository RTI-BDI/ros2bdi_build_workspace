

.DEFAULT_GOAL := help

# Machine specific settings (optional, not committed), e.g.:
#   STREAM_HOST := myserver.example.org
#   SHARED_FOLDER := /home/me/shared
-include local.mk



args = $(filter-out $@,$(MAKECMDGOALS))
args_CMD = $(if $(strip $(args)),$(args),$(CMD))

BUILD = docker build \
	--platform=linux/amd64 \
	--rm  \
	--tag ros2bdi-build-env \
	-f DockerfileBuildEnv \
	.

# Host folder shared with Webots when Webots runs natively on the host machine
# (Mac path by default; on linux: make docker-login SHARED_FOLDER=$HOME/shared).
SHARED_FOLDER ?= /Users/Shared/shared

RUN = docker run \
	--shm-size=4g \
	--platform=linux/amd64 \
	-v ./ros2bdi_ws:/root/ros2bdi_ws \
	-v ./plansys2_ws:/root/plansys2_ws \
	-v ./tmp:/root/tmp \
	-v $(SHARED_FOLDER):/root/shared \
	-e "WEBOTS_SHARED_FOLDER=$(SHARED_FOLDER):/root/shared" \
	--rm -it \
	--name ros2bdi-build-env \
	ros2bdi-build-env \
	$(args_CMD)

# Webots streaming: Webots runs headless inside the container (no GPU/screen needed) and its 3D
# scene can be watched in a web browser at http://<host>:<STREAM_PORT>/index.html
# (targets *-stream). Then start the agents as usual (run-carrier_a, ...) in other terminals.
STREAM_PORT ?= 1235
# Address used to print the viewer URL to be used from another machine: the FQDN if the host
# has one, otherwise its first IP address. Set it in local.mk if a domain name should be used
# instead (e.g. STREAM_HOST := myserver.example.org).
STREAM_HOST ?= $(shell hostname -I 2>/dev/null | awk '{print $$1}')
STREAM_URL = http://$(STREAM_HOST):$(STREAM_PORT)/index.html

RUN_STREAM = docker run \
	--shm-size=4g \
	--platform=linux/amd64 \
	-v ./ros2bdi_ws:/root/ros2bdi_ws \
	-v ./plansys2_ws:/root/plansys2_ws \
	-v ./tmp:/root/tmp \
	-p $(STREAM_PORT):$(STREAM_PORT) \
	-e "WEBOTS_STREAM=1" \
	-e "WEBOTS_STREAM_PORT=$(STREAM_PORT)" \
	--rm -it \
	--name ros2bdi-build-env \
	ros2bdi-build-env \
	$(args_CMD)

RUN_ALL_STREAM_CMD = bash -c "\
	run-headless ros2 launch webots_ros2_simulations blocks_world.launch.py & sleep 15; \
	ros2 launch ros2_bdi_on_webots gripper_a.launch.py & sleep 15; \
	ros2 launch ros2_bdi_on_webots carrier_a.launch.py & sleep 15; \
	ros2 launch ros2_bdi_on_webots carrier_b.launch.py & sleep 15; \
	ros2 launch ros2_bdi_on_webots carrier_c.launch.py"

EXEC = docker exec \
	-it \
	ros2bdi-build-env \
	bash --init-file /ros_entrypoint.sh -i $(if $(strip $(args_CMD)),-c "$(args_CMD)",)

IF_CONTAINER_RUNS=$(shell docker container inspect -f '{{.State.Running}}' ros2bdi-build-env 2>/dev/null)

ifeq (${IF_CONTAINER_RUNS},true)
LOGIN = ${EXEC}
else
LOGIN = ${RUN}
endif

# does the running container publish the Webots streaming port, i.e. was it started by a *-stream target?
STREAM_PORT_PUBLISHED=$(shell docker port ros2bdi-build-env $(STREAM_PORT)/tcp 2>/dev/null)

ifeq (${IF_CONTAINER_RUNS},true)
ifeq (${STREAM_PORT_PUBLISHED},)
LOGIN_STREAM = $(error The container "ros2bdi-build-env" is already running but without the streaming port. Stop it first (Ctrl-C in its terminal, or: docker stop ros2bdi-build-env), then retry.)
else
LOGIN_STREAM = ${EXEC}
endif
else
LOGIN_STREAM = ${RUN_STREAM}
endif



FORWARD2000=$(shell docker container inspect -f '{{.State.Status}}' forwarder-container2000 2>/dev/null)
FORWARD1234=$(shell docker container inspect -f '{{.State.Status}}' forwarder-container1234 2>/dev/null)
ifeq ($(FORWARD2000),)
	FORWARD2000 = "not_found"
endif
ifeq ($(FORWARD1234),)
	FORWARD1234 = "not_found"
endif






.PHONY: help
help:
	@echo "Webots on the host (as before): start the local simulation server first (make webots-linux or webots-mac), then run-world / run-all."
	@echo "Webots in docker, streamed to a browser: make run-world-stream (or run-all-stream), viewer at $(STREAM_URL)"

	@printf "On mac, docker runs on VM, be sure to run forwarding services from VM to host network. ";
	@if [ "${FORWARD2000}" = "running" ] && [ "${FORWARD1234}" = "running" ]; \
	then \
		printf "Forwarding services are RUNNING"; \
	else \
		printf "Forwarding services NOT running"; \
	fi; echo

	@echo
	@cat $(MAKEFILE_LIST) | grep -E '^[a-zA-Z_-]+:.*?## .*$$' | \
		awk 'BEGIN {FS = ":.*?## "}; {printf "\033[36m%-30s\033[0m %s\n", $$1, $$2}'
	@echo


.PHONY: docker-login
docker-login: ## Login to the container. If the container is already running, login into existing one.
	@echo ${LOGIN}
	@echo
	@${LOGIN}

.PHONY: docker-build
docker-build: ## Build the docker ros2bdi-build-env image.
	${BUILD}
	@echo
	@echo "Build finished. Docker image name: \"ros2bdi-build-env\"."

.PHONY: run-world
run-world: ## Login and run world.
	@make docker-login CMD="ros2 launch webots_ros2_simulations blocks_world.launch.py;"

.PHONY: run-carrier_a
run-carrier_a: ## Login and run carrier_a.
	@make docker-login ros2 launch ros2_bdi_on_webots carrier_a.launch.py

.PHONY: run-carrier_b
run-carrier_b: ## Login and run carrier_b.
	@make docker-login ros2 launch ros2_bdi_on_webots carrier_b.launch.py

.PHONY: run-carrier_c
run-carrier_c: ## Login and run carrier_c.
	@make docker-login ros2 launch ros2_bdi_on_webots carrier_c.launch.py

.PHONY: run-gripper_a
run-gripper_a: ## Login and run gripper_a.
	@make docker-login ros2 launch ros2_bdi_on_webots gripper_a.launch.py

.PHONY: run-all
run-all: ## Login and run all.
	@make docker-login CMD="bash -c \"\
		ros2 launch webots_ros2_simulations blocks_world.launch.py & sleep 5; \
		ros2 launch ros2_bdi_on_webots gripper_a.launch.py & sleep 10; \
		ros2 launch ros2_bdi_on_webots carrier_a.launch.py & sleep 10; \
		ros2 launch ros2_bdi_on_webots carrier_b.launch.py & sleep 10; \
		ros2 launch ros2_bdi_on_webots carrier_c.launch.py\" "



.PHONY: docker-login-stream
docker-login-stream: ## Start (or login into) the container running Webots in docker and streamed to a browser.
	@echo "Webots streaming viewer (once the world is running):"
	@echo "    from another machine:  $(STREAM_URL)"
	@echo "    on this machine:       http://localhost:$(STREAM_PORT)/index.html"
	@echo
	@echo ${LOGIN_STREAM}
	@echo
	@${LOGIN_STREAM}

.PHONY: run-world-stream
run-world-stream: ## Run the world with Webots headless in docker, streamed to a browser (then run-carrier_a, ...).
	@make docker-login-stream CMD="run-headless ros2 launch webots_ros2_simulations blocks_world.launch.py;"

.PHONY: stream-dashboard
stream-dashboard: ## Serve the public streaming dashboard and demo controls.
	@STREAM_PORT=$(STREAM_PORT) python3 scripts/stream_dashboard.py

.PHONY: runtime-build
runtime-build: ## Build the standalone runtime image (requires ros2bdi-build-env).
	docker build -f DockerfileRuntime -t ros2bdi-runtime:dev .

.PHONY: runtime-dashboard
runtime-dashboard: ## Serve the public dashboard for the standalone runtime image.
	@BDI_RUNTIME=1 STREAM_PORT=$(STREAM_PORT) python3 scripts/stream_dashboard.py

.PHONY: run-all-stream
run-all-stream: ## Run world (streamed to a browser) and all the agents, all in one container.
	@if [ "$(IF_CONTAINER_RUNS)" = "true" ]; then \
		echo "The container ros2bdi-build-env is already running: start the agents one by one (run-carrier_a, ...) or stop it first."; exit 1; \
	fi
	@echo "Webots streaming viewer (once the world is running):"
	@echo "    from another machine:  $(STREAM_URL)"
	@echo "    on this machine:       http://localhost:$(STREAM_PORT)/index.html"
	@echo
	@${RUN_STREAM} $(RUN_ALL_STREAM_CMD)

.PHONY: forward-stop
forward-stop:
	docker stop forwarder-container2000
	docker stop forwarder-container1234



.PHONY: forward-ssh
forward-ssh: ## After ssh remote host, run this to start forwarding requests toward local host.
	@IP=$$(echo $(SSH_CLIENT) | awk '{print $$1}'); export IP=$$IP; echo $$IP
	@if [ "${FORWARD2000}" != "running" ]; then \
		docker run \
		--rm -d \
		--name=forwarder-container2000 \
		--network=host \
		alpine/socat \
		TCP-LISTEN:2000,fork \
		TCP:${IP}:2000; \
	fi

	@if [ "${FORWARD1234}" != "running" ]; then \
		docker run \
		--rm -d \
		--name=forwarder-container1234 \
		--network=host \
		alpine/socat \
		TCP-LISTEN:1234,fork \
		TCP:${IP}:1234; \
	fi



.PHONY: forward-mac
forward-mac:
	@if [ "${FORWARD2000}" != "running" ]; then \
		docker run \
		--rm -d \
		--name=forwarder-container2000 \
		--network=host \
		alpine/socat \
		TCP-LISTEN:2000,fork \
		TCP:host.docker.internal:2000; \
	fi

	@if [ "${FORWARD1234}" != "running" ]; then \
		docker run \
		--rm -d \
		--name=forwarder-container1234 \
		--network=host \
		alpine/socat \
		TCP-LISTEN:1234,fork \
		TCP:host.docker.internal:1234; \
	fi



.PHONY: webots-mac
webots-mac: forward-mac ## Run local simulation server for Webots on mac.
	export WEBOTS_HOME=/Applications/Webots.app
	python3 $(CURDIR)/scripts/local_simulation_server.py
	docker stop forwarder-container2000
	docker stop forwarder-container1234



.PHONY: webots-linux
webots-linux: ## Run local simulation server for Webots on linux.
	export WEBOTS_HOME=/usr/local/webots"
	python3 $(CURDIR)/scripts/local_simulation_server.py



# catch all target (%) which does nothing to silently ignore all the other "goals" when used as args.
%:
	@true 
