# Changelog

## [16.1.2](https://github.com/pockerman/bitrl/compare/v16.1.1...v16.1.2) (2026-12-27)


### Documentation

* **examples:** every example page shows its code ([1a9be33](https://github.com/pockerman/bitrl/commit/1a9be334899e11614fe661b04d87dcc9125bf7c7))

## [16.1.1](https://github.com/pockerman/bitrl/compare/v16.1.0...v16.1.1) (2026-12-26)


### Bug Fixes

* build against bitsim 22.1 ([89a1d9e](https://github.com/pockerman/bitrl/commit/89a1d9e10ca0eacc60f4e8d2d6871932b71c7b28))

## [16.1.0](https://github.com/pockerman/bitrl/compare/v16.0.0...v16.1.0) (2026-12-18)


### Features

* **games:** AlphaZero on the configured device, and device-aware tensor utilities ([b17b4ae](https://github.com/pockerman/bitrl/commit/b17b4ae83a958a72905a9231831e64423e7be91a))
* **irl:** the neural IRL learners on the configured device ([8a7c615](https://github.com/pockerman/bitrl/commit/8a7c61546af488a062c8c6047b2c8f3f0245de29))

## [16.0.0](https://github.com/pockerman/bitrl/compare/v15.3.0...v16.0.0) (2026-12-18)


### ⚠ BREAKING CHANGES

* **torch:** bitrl::DeviceType is gone; use torch::kCPU or

### Features

* **pg:** parallel, distributed and recurrent PPO on the configured device ([501d01f](https://github.com/pockerman/bitrl/commit/501d01fb326fcf5594598292325a11289c8aeddf))
* **pg:** REINFORCE, A2C and PPO move their networks to the configured device ([1192247](https://github.com/pockerman/bitrl/commit/1192247f05d1bf4e75baaf5c8232be5b058b81d6))


### Refactoring

* **torch:** torch::Device replaces DeviceType ([4cba579](https://github.com/pockerman/bitrl/commit/4cba57959ae4ea0775d45c4c757bd6973119ca08))

## [15.3.0](https://github.com/pockerman/bitrl/compare/v15.2.1...v15.3.0) (2026-12-17)


### Features

* **games:** AlphaZero, with self-play on Connect2 and tic-tac-toe ([0e0aa86](https://github.com/pockerman/bitrl/commit/0e0aa8610cd0333a53502c0dbb367e42f6757f1a))

## [15.2.1](https://github.com/pockerman/bitrl/compare/v15.2.0...v15.2.1) (2026-12-17)


### Bug Fixes

* **examples:** the linear programming IRL smoke test fits a Debug build's time limit ([18551dd](https://github.com/pockerman/bitrl/commit/18551dd84ec7bb1ebec5f9704db1baf10c96b62a))

## [15.2.0](https://github.com/pockerman/bitrl/compare/v15.1.0...v15.2.0) (2026-12-17)


### Features

* **games:** Monte Carlo tree search with AlphaZero's PUCT rule ([878d260](https://github.com/pockerman/bitrl/commit/878d2602386fb4d386e3c7f79a84816d366ce668))

## [15.1.0](https://github.com/pockerman/bitrl/compare/v15.0.0...v15.1.0) (2026-12-17)


### Features

* **games:** two-player games, tic-tac-toe and an exact minimax player ([f199a6b](https://github.com/pockerman/bitrl/commit/f199a6b302283fd3e33ee1343edc52c74d980b31))

## [15.0.0](https://github.com/pockerman/bitrl/compare/v14.0.0...v15.0.0) (2026-12-17)


### ⚠ BREAKING CHANGES

* RLSerialTrainerConfig and MultiAgentTrainerConfig are now TrainerConfig, without a tolerance; RLSerialAgentTrainer::train() returns TrainingResult<EpisodeInfo> and has no episodes_total_rewards() or n_itrs_per_episode(); multi-agent learners' on_episode_begin and on_episode_end are now actions_before_episode_begins(env, episode) and actions_after_episode_ends(env, episode, result).

### Refactoring

* the two trainers share their settings, their result and their hooks ([53646a0](https://github.com/pockerman/bitrl/commit/53646a0b07c909d2fb0ee1fae400e6bc747c7725))

## [14.0.0](https://github.com/pockerman/bitrl/compare/v13.18.2...v14.0.0) (2026-12-16)


### ⚠ BREAKING CHANGES

* bitrl/rl/multi_agent/agent_trainer.h is removed. Use MultiAgentTrainer for AgentTrainer and run_episode for run_agent_episode, with the same arguments.
* bitrl/base/torch_tensor_utils.h is now bitrl/utils/torch_tensor_utils.h; AlphaVector, AlphaVectorPolicy and MLPPolicy are in bitrl/rl/policies/ and bitrl::rl::policies; episode_return() is in bitrl/rl/algorithms/es/evolution_strategy.h; discrete_world_concept is in bitrl/envs/envs_concepts.h and bitrl::envs; bitrl/rl/rl_mixins.h, with_q_table_mixin, max_action() and with_dynamics_mixin are removed.
* VectorTimeStep, bitrl/utils/lambda_utils.h and bitrl/utils/loss_type.h are removed, and ScalarDiscreteSpace::sample takes no use_end argument.

### Refactoring

* every header where it belongs, and rl_mixins split into its two users ([301c484](https://github.com/pockerman/bitrl/commit/301c4844cde097369ae34b488fa117d8238c7375))
* one multi-agent trainer, for a team and for one agent of a distributed training ([821dfe8](https://github.com/pockerman/bitrl/commit/821dfe84076db0a545281b23d1e3e27c8f7bca24))
* remove dead code, and the end of the space from ScalarDiscreteSpace::sample ([61f9def](https://github.com/pockerman/bitrl/commit/61f9def5c9465cfea73a4a654707c658defd9b5c))

## [13.18.2](https://github.com/pockerman/bitrl/compare/v13.18.1...v13.18.2) (2026-12-16)


### Documentation

* the README's first two GIFs in the gallery, like the rest ([#335](https://github.com/pockerman/bitrl/issues/335)) ([72349d0](https://github.com/pockerman/bitrl/commit/72349d040692fb624d9ffefcd11ff1329c1fc24e))

## [13.18.1](https://github.com/pockerman/bitrl/compare/v13.18.0...v13.18.1) (2026-12-16)


### Documentation

* every GIF of the README shown the same way ([#333](https://github.com/pockerman/bitrl/issues/333)) ([9043fd0](https://github.com/pockerman/bitrl/commit/9043fd0465c39e3c4aead467a7347780bd5b231d))

## [13.18.0](https://github.com/pockerman/bitrl/compare/v13.17.0...v13.18.0) (2026-12-16)


### Features

* **irl:** learning from preferences while PPO learns ([#331](https://github.com/pockerman/bitrl/issues/331)) ([5efab1b](https://github.com/pockerman/bitrl/commit/5efab1b402f7403a04962bcbe9e40404cd4938e6))

## [13.17.0](https://github.com/pockerman/bitrl/compare/v13.16.0...v13.17.0) (2026-12-16)


### Features

* **irl:** a reward learned from comparisons, with T-REX and D-REX ([#328](https://github.com/pockerman/bitrl/issues/328)) ([b873229](https://github.com/pockerman/bitrl/commit/b87322984f1b80b82cebeb54be2ea772f657d6a7))
* **irl:** walls in FeatureGridWorld, and AIRL's reward after the dynamics change ([#327](https://github.com/pockerman/bitrl/issues/327)) ([20426e4](https://github.com/pockerman/bitrl/commit/20426e411966fde92d1f8c357414cca5fd83328c))

## [13.16.0](https://github.com/pockerman/bitrl/compare/v13.15.3...v13.16.0) (2026-12-16)


### Features

* **irl:** linear programming IRL, and a simplex method to solve it ([#325](https://github.com/pockerman/bitrl/issues/325)) ([2f736df](https://github.com/pockerman/bitrl/commit/2f736dfee8be3bb562d851b2e7f17b39a808b77a))

## [13.15.3](https://github.com/pockerman/bitrl/compare/v13.15.2...v13.15.3) (2026-12-16)


### Documentation

* a README that points to the documentation site ([#323](https://github.com/pockerman/bitrl/issues/323)) ([4e3dc79](https://github.com/pockerman/bitrl/commit/4e3dc79f2864993d9bb8ce17b6fbf1e1793006f6))

## [13.15.2](https://github.com/pockerman/bitrl/compare/v13.15.1...v13.15.2) (2026-12-16)


### Documentation

* **examples:** possible fixes for the Chrono warehouse robot's learning ([#321](https://github.com/pockerman/bitrl/issues/321)) ([2fd60a1](https://github.com/pockerman/bitrl/commit/2fd60a1fe7ddd4fcbbbd5b8210a5ccc1d8261226))

## [13.15.1](https://github.com/pockerman/bitrl/compare/v13.15.0...v13.15.1) (2026-12-16)


### Bug Fixes

* **irl:** MaxEnt IRL from the demonstrations' starts, and a prior so it converges ([#319](https://github.com/pockerman/bitrl/issues/319)) ([4f61021](https://github.com/pockerman/bitrl/commit/4f61021af0264381c19994420eb655b4c8df1714))

## [13.15.0](https://github.com/pockerman/bitrl/compare/v13.14.1...v13.15.0) (2026-12-16)


### Features

* **irl:** an absorbing state for GAIL, so ending an episode is not worth 0 ([#317](https://github.com/pockerman/bitrl/issues/317)) ([9b0afa6](https://github.com/pockerman/bitrl/commit/9b0afa64cd7a60011aa621c5eebf6021555d793d))

## [13.14.1](https://github.com/pockerman/bitrl/compare/v13.14.0...v13.14.1) (2026-12-16)


### Bug Fixes

* **irl:** AIRL's shaping reads the whole pose, so it learns the expert's value ([#315](https://github.com/pockerman/bitrl/issues/315)) ([f45bdb9](https://github.com/pockerman/bitrl/commit/f45bdb9854494d7ca3a520fefa1b259776a44d75))

## [13.14.0](https://github.com/pockerman/bitrl/compare/v13.13.0...v13.14.0) (2026-12-15)


### Features

* **irl:** AIRL, and the warehouse robot's reward from a scripted controller ([#313](https://github.com/pockerman/bitrl/issues/313)) ([2af90c1](https://github.com/pockerman/bitrl/commit/2af90c1dbf6d08583d3e4f1e9136d6a8837d4277))

## [13.13.0](https://github.com/pockerman/bitrl/compare/v13.12.0...v13.13.0) (2026-12-15)


### Features

* **irl:** GAIL with bitrl's PPO, on CartPole ([#311](https://github.com/pockerman/bitrl/issues/311)) ([6350ef8](https://github.com/pockerman/bitrl/commit/6350ef8cc53092bfaaa6be66f800dbe149d29f61))

## [13.12.0](https://github.com/pockerman/bitrl/compare/v13.11.0...v13.12.0) (2026-12-15)


### Features

* **irl:** deep maximum-entropy IRL, and the objective MaxEnt ascends ([#309](https://github.com/pockerman/bitrl/issues/309)) ([90a0e02](https://github.com/pockerman/bitrl/commit/90a0e0242393aebb12f8e18413116e7b799eeae7))

## [13.11.0](https://github.com/pockerman/bitrl/compare/v13.10.0...v13.11.0) (2026-12-15)


### Features

* **irl:** maximum-entropy IRL, soft value iteration and the expected value difference ([#307](https://github.com/pockerman/bitrl/issues/307)) ([4ddd2d0](https://github.com/pockerman/bitrl/commit/4ddd2d0603d391794a1b63824c8f34f1d6355037))

## [13.10.0](https://github.com/pockerman/bitrl/compare/v13.9.0...v13.10.0) (2026-12-15)


### Features

* **irl:** apprenticeship learning by the projection method ([#305](https://github.com/pockerman/bitrl/issues/305)) ([70ee8a9](https://github.com/pockerman/bitrl/commit/70ee8a9b98dca0c37fa4f14c30f94588059e4555))

## [13.9.0](https://github.com/pockerman/bitrl/compare/v13.8.1...v13.9.0) (2026-12-15)


### Features

* **irl:** behaviour cloning, tabular and with a network, and DAgger's labels ([#303](https://github.com/pockerman/bitrl/issues/303)) ([af157b8](https://github.com/pockerman/bitrl/commit/af157b8d6215e43898b0a9d251166cc9cff76aff))

## [13.8.1](https://github.com/pockerman/bitrl/compare/v13.8.0...v13.8.1) (2026-12-15)


### Documentation

* **examples:** list the Chrono warehouse robot under partial observability ([#301](https://github.com/pockerman/bitrl/issues/301)) ([d6d721e](https://github.com/pockerman/bitrl/commit/d6d721e78c57c164a175715536e93ef556a6d8cb))

## [13.8.0](https://github.com/pockerman/bitrl/compare/v13.7.2...v13.8.0) (2026-12-15)


### Features

* **irl:** demonstrations, a linear reward, a learned-reward wrapper and a grid of terrain ([#298](https://github.com/pockerman/bitrl/issues/298)) ([4b4d5ec](https://github.com/pockerman/bitrl/commit/4b4d5ec9b7950110885f3f9ba18e166d0454d3ad))

## [13.7.2](https://github.com/pockerman/bitrl/compare/v13.7.1...v13.7.2) (2026-12-15)


### Documentation

* **examples:** a page for the Chrono warehouse robot ([#297](https://github.com/pockerman/bitrl/issues/297)) ([7fa6143](https://github.com/pockerman/bitrl/commit/7fa61435e189c8d9b35dd88e216ef5d0b3c404af))

## [13.7.1](https://github.com/pockerman/bitrl/compare/v13.7.0...v13.7.1) (2026-12-15)


### Performance

* **envs:** discrete POMDP steps build no information map until the episode ends ([#295](https://github.com/pockerman/bitrl/issues/295)) ([ca730c6](https://github.com/pockerman/bitrl/commit/ca730c6bec1612fff94fae3007c04cfe271bcd04))

## [13.7.0](https://github.com/pockerman/bitrl/compare/v13.6.0...v13.7.0) (2026-12-15)


### Features

* **examples:** warehouse robot task in Project Chrono ([#293](https://github.com/pockerman/bitrl/issues/293)) ([eb43e4b](https://github.com/pockerman/bitrl/commit/eb43e4b1f1980c902ee8b839e002f312ffd770b1))

## [13.6.0](https://github.com/pockerman/bitrl/compare/v13.5.0...v13.6.0) (2026-12-14)


### Features

* a robot in a warehouse that must reach the goal without knowing where it starts ([#280](https://github.com/pockerman/bitrl/issues/280)) ([faf5a72](https://github.com/pockerman/bitrl/commit/faf5a727a0a8953af8d6397e7c81613a7a5a29cc))

## [13.5.0](https://github.com/pockerman/bitrl/compare/v13.4.0...v13.5.0) (2026-12-14)


### Features

* an asymmetric actor-critic, whose critic reads the hidden state ([#278](https://github.com/pockerman/bitrl/issues/278)) ([cd3285a](https://github.com/pockerman/bitrl/commit/cd3285a8caf575b27eaa1648789e14c0901467a8))

## [13.4.0](https://github.com/pockerman/bitrl/compare/v13.3.0...v13.4.0) (2026-12-14)


### Features

* PPO with a recurrent policy, trained on sequences ([#276](https://github.com/pockerman/bitrl/issues/276)) ([8bd0ac7](https://github.com/pockerman/bitrl/commit/8bd0ac72d4b470534d363236fb07b23c1c7927c2))

## [13.3.0](https://github.com/pockerman/bitrl/compare/v13.2.0...v13.3.0) (2026-12-13)


### Features

* POMCP, planning by simulation with a belief of particles ([#273](https://github.com/pockerman/bitrl/issues/273)) ([6b691a8](https://github.com/pockerman/bitrl/commit/6b691a84c3447b460364f7e046d6e9ba40cd1dcb))


### Documentation

* the output of the hallway example ([#274](https://github.com/pockerman/bitrl/issues/274)) ([c7095fd](https://github.com/pockerman/bitrl/commit/c7095fda0460a2962c171a05f42970289fe42b1a))

## [13.2.0](https://github.com/pockerman/bitrl/compare/v13.1.0...v13.2.0) (2026-12-13)


### Features

* a Bayes belief, QMDP and point-based value iteration for POMDPs ([#270](https://github.com/pockerman/bitrl/issues/270)) ([aa43497](https://github.com/pockerman/bitrl/commit/aa43497fa777296962c2394bbdb700dcd2687b25))

## [13.1.0](https://github.com/pockerman/bitrl/compare/v13.0.0...v13.1.0) (2026-12-13)


### Features

* POMDP environments with known models ([#267](https://github.com/pockerman/bitrl/issues/267)) ([286c276](https://github.com/pockerman/bitrl/commit/286c2760675f0d8ce4d6fbd87c6a2981dbebed45))

## [13.0.0](https://github.com/pockerman/bitrl/compare/v12.0.3...v13.0.0) (2026-12-13)


### ⚠ BREAKING CHANGES

* require bitsim 12, and run the examples' smoke tests ([#263](https://github.com/pockerman/bitrl/issues/263))

### Features

* partially observable environments and observation wrappers ([#264](https://github.com/pockerman/bitrl/issues/264)) ([8f17d55](https://github.com/pockerman/bitrl/commit/8f17d5503bf08588d90c7bafb75164b378641272))


### Build

* require bitsim 12, and run the examples' smoke tests ([#263](https://github.com/pockerman/bitrl/issues/263)) ([119c3a6](https://github.com/pockerman/bitrl/commit/119c3a6ef039b1c5cdd6b0a9ce5c5445af4e9817))

## [12.0.3](https://github.com/pockerman/bitrl/compare/v12.0.2...v12.0.3) (2026-12-09)


### Documentation

* add the bitrl logo ([#261](https://github.com/pockerman/bitrl/issues/261)) ([b6e192f](https://github.com/pockerman/bitrl/commit/b6e192f9efccc33ebec408ea2378d3eb9d69ed91))

## [12.0.2](https://github.com/pockerman/bitrl/compare/v12.0.1...v12.0.2) (2026-12-08)


### Bug Fixes

* **build:** require bitsim 9.1 ([#259](https://github.com/pockerman/bitrl/issues/259)) ([c2cc68d](https://github.com/pockerman/bitrl/commit/c2cc68d7b1d2ef52742ef2874de2bed5da7d2a5d))

## [12.0.1](https://github.com/pockerman/bitrl/compare/v12.0.0...v12.0.1) (2026-12-08)


### Bug Fixes

* **build:** require bitsim 9 ([#257](https://github.com/pockerman/bitrl/issues/257)) ([c69d07c](https://github.com/pockerman/bitrl/commit/c69d07c010563fffcecee7549d46fb24034adb6f))

## [12.0.0](https://github.com/pockerman/bitrl/compare/v11.0.1...v12.0.0) (2026-12-07)


### ⚠ BREAKING CHANGES

* bitrl needs bitsim 8.

### Refactoring

* write_vector, bitsim 8, and markov_chain's own show_transitions ([#255](https://github.com/pockerman/bitrl/issues/255)) ([0d0b84f](https://github.com/pockerman/bitrl/commit/0d0b84f598526453191a77cf89738c23f65d618d))

## [11.0.1](https://github.com/pockerman/bitrl/compare/v11.0.0...v11.0.1) (2026-12-07)


### Bug Fixes

* **build:** require bitsim 7 ([#253](https://github.com/pockerman/bitrl/issues/253)) ([93d541b](https://github.com/pockerman/bitrl/commit/93d541b5a3423d3e3d004e85c1eae65387e3a302))

## [11.0.0](https://github.com/pockerman/bitrl/compare/v10.0.0...v11.0.0) (2026-12-07)


### ⚠ BREAKING CHANGES

* bitrl needs bitsim 6.

### Refactoring

* print with bitsim's print_utils.h ([#251](https://github.com/pockerman/bitrl/issues/251)) ([ec48f32](https://github.com/pockerman/bitrl/commit/ec48f326be9ee863a2ed17038b2096a03995667f))

## [10.0.0](https://github.com/pockerman/bitrl/compare/v9.1.1...v10.0.0) (2026-12-07)


### ⚠ BREAKING CHANGES

* bitrl needs bitsim 6.

### Refactoring

* define the RL types in bitrl and require bitsim 6 ([#249](https://github.com/pockerman/bitrl/issues/249)) ([ef064f2](https://github.com/pockerman/bitrl/commit/ef064f21a057c8d56246ad5d07b01b67d195d8e2))

## [9.1.1](https://github.com/pockerman/bitrl/compare/v9.1.0...v9.1.1) (2026-12-07)


### Bug Fixes

* build with GCC 13 and format the evolution-strategy files ([#247](https://github.com/pockerman/bitrl/issues/247)) ([2f2fb31](https://github.com/pockerman/bitrl/commit/2f2fb3194037921238a1971bec4f4f91c52f30b2))

## [9.1.0](https://github.com/pockerman/bitrl/compare/v9.0.1...v9.1.0) (2026-12-06)


### Features

* **examples:** ppo_lunar_lander --clip-critic clips the critic's gradient ([#244](https://github.com/pockerman/bitrl/issues/244)) ([2fed9ea](https://github.com/pockerman/bitrl/commit/2fed9ea029ce5c22a94f717b8ef2f16db3a0b582))

## [9.0.1](https://github.com/pockerman/bitrl/compare/v9.0.0...v9.0.1) (2026-12-06)


### Bug Fixes

* **pg:** PPOSolver clips gradients and records the critic loss ([#242](https://github.com/pockerman/bitrl/issues/242)) ([21a883c](https://github.com/pockerman/bitrl/commit/21a883c3608d3137d87bda683569998df4e2eadd))

## [9.0.0](https://github.com/pockerman/bitrl/compare/v8.0.1...v9.0.0) (2026-12-05)


### ⚠ BREAKING CHANGES

* **network:** bitrl needs bitrl-rest-api 1.x. Code that passes the old URL, http://<host>:8001/api, to RESTRLEnvClient must pass .../api/v1.

### Features

* **network:** talk to bitrl-rest-api v1, at /api/v1 ([#239](https://github.com/pockerman/bitrl/issues/239)) ([f639f49](https://github.com/pockerman/bitrl/commit/f639f49cdd9ed71e1c8f3326ee5e27433dc1fe04))


### Bug Fixes

* **network:** TensorboardServer::add_text posts to /add-text ([#240](https://github.com/pockerman/bitrl/issues/240)) ([1b8dfc4](https://github.com/pockerman/bitrl/commit/1b8dfc4f9c5890b7c5c9513ca66ba22cc6bfe92a))

## [8.0.1](https://github.com/pockerman/bitrl/compare/v8.0.0...v8.0.1) (2026-12-05)


### Bug Fixes

* **envs:** sample only the actions an environment has ([#237](https://github.com/pockerman/bitrl/issues/237)) ([ad598b7](https://github.com/pockerman/bitrl/commit/ad598b79b944d18539990be42dea6cac45c47c50))

## [8.0.0](https://github.com/pockerman/bitrl/compare/v7.4.0...v8.0.0) (2026-12-05)


### ⚠ BREAKING CHANGES

* **envs:** AcrobotV and GymnasiumVecEnvBase are removed.
* **envs:** AcrobotV and GymnasiumVecEnvBase are removed.

### Features

* evolution strategies ([#233](https://github.com/pockerman/bitrl/issues/233)) ([cee08f5](https://github.com/pockerman/bitrl/commit/cee08f50a7690b55b9c4dde1b205a432821b1207))


### Refactoring

* **envs:** remove the AcrobotV vector environment ([#235](https://github.com/pockerman/bitrl/issues/235)) ([c030e17](https://github.com/pockerman/bitrl/commit/c030e17bf007db066f26382b531f5c10943796fa))
* **envs:** remove the AcrobotV vector environment ([#236](https://github.com/pockerman/bitrl/issues/236)) ([76f6649](https://github.com/pockerman/bitrl/commit/76f6649bf88a6a7320a296db9d35db19aca14b4c))

## [7.4.0](https://github.com/pockerman/bitrl/compare/v7.3.0...v7.4.0) (2026-11-23)


### Features

* evolution strategies ([#229](https://github.com/pockerman/bitrl/issues/229)) ([14d39bf](https://github.com/pockerman/bitrl/commit/14d39bf3b11522f3118c5f65a003a3ed37250964))


### Bug Fixes

* **multi-agent:** repair IndependentQLearning after a bad merge ([#228](https://github.com/pockerman/bitrl/issues/228)) ([7be57f4](https://github.com/pockerman/bitrl/commit/7be57f47ec423aff62a88f805b5a30d47bbb77d7))
* **multi-agent:** repair IndependentQLearning after a bad merge ([#231](https://github.com/pockerman/bitrl/issues/231)) ([921f9a0](https://github.com/pockerman/bitrl/commit/921f9a0997731efb44e2a698ea1369934eb07a31))

## [7.3.0](https://github.com/pockerman/bitrl/compare/v7.2.0...v7.3.0) (2026-11-23)


### Features

* distributed ppo ([#224](https://github.com/pockerman/bitrl/issues/224)) ([13cb054](https://github.com/pockerman/bitrl/commit/13cb054390fb78156231a4cc9fc5fc0076bff7e0))
* parallel ppo ([#223](https://github.com/pockerman/bitrl/issues/223)) ([9687287](https://github.com/pockerman/bitrl/commit/96872879175314734608374704270cfa776856f9))

## [7.2.0](https://github.com/pockerman/bitrl/compare/v7.1.0...v7.2.0) (2026-11-23)


### Features

* distributed multi agent ([#225](https://github.com/pockerman/bitrl/issues/225)) ([dbb8d0c](https://github.com/pockerman/bitrl/commit/dbb8d0c3328c0c0053d38256aaaeec14dd3fa23d))
* multi agent ([#220](https://github.com/pockerman/bitrl/issues/220)) ([9fa4a13](https://github.com/pockerman/bitrl/commit/9fa4a13eb9168d238d8f652859f1f6debcba4458))

## [7.1.0](https://github.com/pockerman/bitrl/compare/v7.0.0...v7.1.0) (2026-11-22)


### Features

* distributed multi agent ([#221](https://github.com/pockerman/bitrl/issues/221)) ([ee0af93](https://github.com/pockerman/bitrl/commit/ee0af932821be679156b13f4bcf26b3903f6ea96))

## [7.0.0](https://github.com/pockerman/bitrl/compare/v6.0.1...v7.0.0) (2026-11-22)


### ⚠ BREAKING CHANGES

* bitrl needs bitsim 5, the first bitsim that logs with spdlog, and neither links Boost.Log nor defines BOOST_LOG_DYN_LINK any more. Code that logged with BOOST_LOG_TRIVIAL through bitrl must link Boost.Log itself or move to bitrl/base/bitrl_log.h.
* building needs bitsim 3.0.0 or later.

### Features

* add envs ([#181](https://github.com/pockerman/bitrl/issues/181)) ([0acbe78](https://github.com/pockerman/bitrl/commit/0acbe7844553daed0ccc6fda9d3dc429c9fbe7ae))
* **algorithms:** ppo cartpole ([#209](https://github.com/pockerman/bitrl/issues/209)) ([cc6de7b](https://github.com/pockerman/bitrl/commit/cc6de7baa8e0928961b7365c08174b154d9a9e93))
* **examples:** export and log experiments ([#206](https://github.com/pockerman/bitrl/issues/206)) ([27ed5b5](https://github.com/pockerman/bitrl/commit/27ed5b5e338b0ae11b619fdaac00ea4d301ca72f))
* **examples:** pytorch policy network ([#204](https://github.com/pockerman/bitrl/issues/204)) ([6e6e8e8](https://github.com/pockerman/bitrl/commit/6e6e8e8d2a1a1498121aaf431d75f8ac77b46e6c))
* log with bitsim's spdlog logger instead of Boost.Log ([#211](https://github.com/pockerman/bitrl/issues/211)) ([d717718](https://github.com/pockerman/bitrl/commit/d7177184bc2ed6927e359939ceb1df3cc390ba54))
* mcts line following ([#196](https://github.com/pockerman/bitrl/issues/196)) ([e92a059](https://github.com/pockerman/bitrl/commit/e92a059485c611778c54b8563300134e3b5afaea))
* multi agent ([#218](https://github.com/pockerman/bitrl/issues/218)) ([2e4257a](https://github.com/pockerman/bitrl/commit/2e4257aff89e0533917afe377036d5abcc3e690c))
* **multi-agent:** multi-agent environments, trainer and independent … ([#214](https://github.com/pockerman/bitrl/issues/214)) ([25bc986](https://github.com/pockerman/bitrl/commit/25bc9868a43ef89daadb3d4130d56cb30816e07e))


### Bug Fixes

* **algorithms:** SARSA takes the next action from the next state ([#199](https://github.com/pockerman/bitrl/issues/199)) ([ce2d590](https://github.com/pockerman/bitrl/commit/ce2d5905593ed1fec410f853f11806b8d6912c8b))
* expected sarsa ([#198](https://github.com/pockerman/bitrl/issues/198)) ([4647e91](https://github.com/pockerman/bitrl/commit/4647e9182bff2e6c7750436cb59098fa1026681d))
* fix compiler warnings ([#190](https://github.com/pockerman/bitrl/issues/190)) ([6ec6ece](https://github.com/pockerman/bitrl/commit/6ec6eced8a8c239b3138e254ff9d533a02b013f3))
* fix multi agent bug ([#216](https://github.com/pockerman/bitrl/issues/216)) ([3d3cb71](https://github.com/pockerman/bitrl/commit/3d3cb719b562c27b22cd332261e39a50b87da8af))
* port the unused headers that were left on the cubeai API ([#195](https://github.com/pockerman/bitrl/issues/195)) ([39e942f](https://github.com/pockerman/bitrl/commit/39e942f10e495f199b1d07377294de9c2d34beac))
* rest json content type ([#208](https://github.com/pockerman/bitrl/issues/208)) ([3c0e1ff](https://github.com/pockerman/bitrl/commit/3c0e1ff58564c0273fef1df2bd749a708596cb17))


### Refactoring

* **examples:** put the examples in numbered sections, and make the README about reinforcement learning ([#203](https://github.com/pockerman/bitrl/issues/203)) ([e3fc644](https://github.com/pockerman/bitrl/commit/e3fc644e2bfb02d2effd2b7e4c13b36b94b9e845))


### Documentation

* fix the pages of examples 8, 13 and 14 ([#182](https://github.com/pockerman/bitrl/issues/182)) ([82df9e6](https://github.com/pockerman/bitrl/commit/82df9e6db4b2e333973436930329b1f6ddece1e8))
* link the renamed docs site ([#213](https://github.com/pockerman/bitrl/issues/213)) ([eb6a08f](https://github.com/pockerman/bitrl/commit/eb6a08f10796ce42c3a15176c4d308bce6c22c5b))
* rewrite the page of example 14 ([#184](https://github.com/pockerman/bitrl/issues/184)) ([12a0fe5](https://github.com/pockerman/bitrl/commit/12a0fe5b0a3b49fa5dcf2ca2b3fbe693e0b8683c))
* show the Monte Carlo tree search of the line following example in the README ([#201](https://github.com/pockerman/bitrl/issues/201)) ([e9c461f](https://github.com/pockerman/bitrl/commit/e9c461f3b8d56146ff7e23f6d1c124c4aebdeee9))


### Build

* require bitsim 3 ([#183](https://github.com/pockerman/bitrl/issues/183)) ([64bb1cd](https://github.com/pockerman/bitrl/commit/64bb1cd6e1d305c786d5f686b15dc092646bb633))

## [6.0.1](https://github.com/pockerman/bitrl/compare/v6.0.0...v6.0.1) (2026-11-22)


### Bug Fixes

* fix multi agent bug ([#216](https://github.com/pockerman/bitrl/issues/216)) ([3d3cb71](https://github.com/pockerman/bitrl/commit/3d3cb719b562c27b22cd332261e39a50b87da8af))

## [6.0.0](https://github.com/pockerman/bitrl/compare/v5.3.0...v6.0.0) (2026-11-21)


### ⚠ BREAKING CHANGES

* bitrl needs bitsim 5, the first bitsim that logs with spdlog, and neither links Boost.Log nor defines BOOST_LOG_DYN_LINK any more. Code that logged with BOOST_LOG_TRIVIAL through bitrl must link Boost.Log itself or move to bitrl/base/bitrl_log.h.

### Features

* log with bitsim's spdlog logger instead of Boost.Log ([#211](https://github.com/pockerman/bitrl/issues/211)) ([d717718](https://github.com/pockerman/bitrl/commit/d7177184bc2ed6927e359939ceb1df3cc390ba54))


### Documentation

* link the renamed docs site ([#213](https://github.com/pockerman/bitrl/issues/213)) ([eb6a08f](https://github.com/pockerman/bitrl/commit/eb6a08f10796ce42c3a15176c4d308bce6c22c5b))

## [5.3.0](https://github.com/pockerman/bitrl/compare/v5.2.0...v5.3.0) (2026-11-21)


### Features

* **algorithms:** ppo cartpole ([#209](https://github.com/pockerman/bitrl/issues/209)) ([cc6de7b](https://github.com/pockerman/bitrl/commit/cc6de7baa8e0928961b7365c08174b154d9a9e93))

## [5.2.0](https://github.com/pockerman/bitrl/compare/v5.1.2...v5.2.0) (2026-11-21)


### Features

* **examples:** export and log experiments ([#206](https://github.com/pockerman/bitrl/issues/206)) ([27ed5b5](https://github.com/pockerman/bitrl/commit/27ed5b5e338b0ae11b619fdaac00ea4d301ca72f))

## [5.1.2](https://github.com/pockerman/bitrl/compare/v5.1.1...v5.1.2) (2026-11-21)


### Refactoring

* **examples:** put the examples in numbered sections, and make the README about reinforcement learning ([#203](https://github.com/pockerman/bitrl/issues/203)) ([e3fc644](https://github.com/pockerman/bitrl/commit/e3fc644e2bfb02d2effd2b7e4c13b36b94b9e845))


### Documentation

* show the Monte Carlo tree search of the line following example in the README ([#201](https://github.com/pockerman/bitrl/issues/201)) ([e9c461f](https://github.com/pockerman/bitrl/commit/e9c461f3b8d56146ff7e23f6d1c124c4aebdeee9))

## [5.1.1](https://github.com/pockerman/bitrl/compare/v5.1.0...v5.1.1) (2026-11-20)


### Bug Fixes

* **algorithms:** SARSA takes the next action from the next state ([#199](https://github.com/pockerman/bitrl/issues/199)) ([ce2d590](https://github.com/pockerman/bitrl/commit/ce2d5905593ed1fec410f853f11806b8d6912c8b))
* expected sarsa ([#198](https://github.com/pockerman/bitrl/issues/198)) ([4647e91](https://github.com/pockerman/bitrl/commit/4647e9182bff2e6c7750436cb59098fa1026681d))

## [5.1.0](https://github.com/pockerman/bitrl/compare/v5.0.0...v5.1.0) (2026-11-20)


### Features

* mcts line following ([#196](https://github.com/pockerman/bitrl/issues/196)) ([e92a059](https://github.com/pockerman/bitrl/commit/e92a059485c611778c54b8563300134e3b5afaea))

## [5.0.0](https://github.com/pockerman/bitrl/compare/v4.0.0...v5.0.0) (2026-11-20)


### ⚠ BREAKING CHANGES

* building needs bitsim 3.0.0 or later.

### Features

* add envs ([#181](https://github.com/pockerman/bitrl/issues/181)) ([0acbe78](https://github.com/pockerman/bitrl/commit/0acbe7844553daed0ccc6fda9d3dc429c9fbe7ae))


### Bug Fixes

* fix compiler warnings ([#190](https://github.com/pockerman/bitrl/issues/190)) ([6ec6ece](https://github.com/pockerman/bitrl/commit/6ec6eced8a8c239b3138e254ff9d533a02b013f3))
* port the unused headers that were left on the cubeai API ([#195](https://github.com/pockerman/bitrl/issues/195)) ([39e942f](https://github.com/pockerman/bitrl/commit/39e942f10e495f199b1d07377294de9c2d34beac))


### Documentation

* fix the pages of examples 8, 13 and 14 ([#182](https://github.com/pockerman/bitrl/issues/182)) ([82df9e6](https://github.com/pockerman/bitrl/commit/82df9e6db4b2e333973436930329b1f6ddece1e8))
* rewrite the page of example 14 ([#184](https://github.com/pockerman/bitrl/issues/184)) ([12a0fe5](https://github.com/pockerman/bitrl/commit/12a0fe5b0a3b49fa5dcf2ca2b3fbe693e0b8683c))


### Build

* require bitsim 3 ([#183](https://github.com/pockerman/bitrl/issues/183)) ([64bb1cd](https://github.com/pockerman/bitrl/commit/64bb1cd6e1d305c786d5f686b15dc092646bb633))
