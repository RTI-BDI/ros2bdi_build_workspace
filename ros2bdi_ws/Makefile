

.DEFAULT_GOAL := help



.PHONY: help
help:
	@cat $(MAKEFILE_LIST) | grep -E '^[a-zA-Z_-]+:.*?## .*$$' | \
		awk 'BEGIN {FS = ":.*?## "}; {printf "\033[36m%-30s\033[0m %s\n", $$1, $$2}'



.PHONY: run-world
run-world: ## Run world.
	ros2 launch webots_ros2_simulations blocks_world.launch.py

.PHONY: run-carrier_a
run-carrier_a: ## Run carrier_a.
	ros2 launch ros2_bdi_on_webots carrier_a.launch.py

.PHONY: run-carrier_b
run-carrier_b: ## Run carrier_b.
	ros2 launch ros2_bdi_on_webots carrier_b.launch.py

.PHONY: run-carrier_c
run-carrier_c: ## Run carrier_c.
	ros2 launch ros2_bdi_on_webots carrier_c.launch.py

.PHONY: run-gripper_a
run-gripper_a: ## Run gripper_a.
	ros2 launch ros2_bdi_on_webots gripper_a.launch.py

.PHONY: run-all
run-all: ## Run all.
	bash -c \"\
	ros2 launch webots_ros2_simulations blocks_world.launch.py & sleep 5; \
	ros2 launch ros2_bdi_on_webots gripper_a.launch.py & sleep 10; \
	ros2 launch ros2_bdi_on_webots carrier_a.launch.py & sleep 10; \
	ros2 launch ros2_bdi_on_webots carrier_b.launch.py & sleep 10; \
	ros2 launch ros2_bdi_on_webots carrier_c.launch.py\"



.PHONY: run-javaff
run-javaff: ## Run ros2 run javaff javaff_nodes
	/root/ros2bdi_ws/install/JavaFF/lib/JavaFF/javaff_nodes ! ! ! d e b u g = T r u e ! ! ! @ @ @ m i n _ c o m m i t _ s t e p s = 1 @ @ @ $ $ $ s i m _ t o _ n = i n f $ $ $ ? ? ? / r o o t / r o s 2 b d i _ w s / i n s t a l l / r o s 2 _ b d i _ o n _ l i t t e r _ w o r l d / s h a r e / r o s 2 _ b d i _ o n _ l i t t e r _ w o r l d / p d d l / r e c y c l i n g - a g e n t - d o m a i n . p d d l ? ? ? --ros-args -r __node:=javaff_nodes -r __ns:=/plastic_agent
	
.PHONY: run-plastic
run-plastic: ## Run plastic.
	ros2 launch ros2_bdi_on_litter_world plastic_agent.launch.py

.PHONY: run-paper
run-paper: ## Run paper.
	ros2 launch ros2_bdi_on_litter_world paper_agent.launch.py

.PHONY: run-litter
run-litter: ## Run litter.
	ros2 run litter_world litter_world_ros2_controller --ros-args -p init_world:=./src/ROS2-BDI/simulations/litter_world/init/c_7x7.json -p upd_interval:=1600 -p show_agent_view:=plastic_agent -p world_size_px:=400

.PHONY: right
right: ## move plastic agent right.
	ros2 action send_goal /cmd_plastic_agent_move litter_world_interfaces/action/CmdPose "{cmd: {x: 0, y: 1} }"

.PHONY: down
down: ## move plastic agent down.
	ros2 action send_goal /cmd_plastic_agent_move litter_world_interfaces/action/CmdPose "{cmd: {x: 1, y: 0} }"