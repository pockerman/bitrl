# Inverse reinforcement learning: rewards recovered from the demonstrations of an expert, and the
# policies trained on them.
bitrl_add_example(expert_demonstrations SMOKE_TEST SMOKE_ARGS --demonstrations 5)
bitrl_add_example(behaviour_cloning SMOKE_TEST SMOKE_ARGS --tests 10 --epochs 2)
bitrl_add_example(apprenticeship_learning SMOKE_TEST SMOKE_ARGS --demonstrations 5 --iterations 3)
bitrl_add_example(max_entropy_irl SMOKE_TEST SMOKE_ARGS --demonstrations 5 --iterations 5)
bitrl_add_example(ranked_demonstrations SMOKE_TEST SMOKE_ARGS --episodes 2 --pairs 50 --epochs 2)
bitrl_add_example(preferences_cartpole SMOKE_TEST SMOKE_ARGS --episodes 10 --labels 2)
bitrl_add_example(linear_programming_irl SMOKE_TEST SMOKE_ARGS --bisections 1)
bitrl_add_example(deep_max_entropy_irl SMOKE_TEST SMOKE_ARGS --demonstrations 5 --iterations 5)
bitrl_add_example(gail_cartpole SMOKE_TEST SMOKE_ARGS --demonstrations 2 --episodes 10)
bitrl_add_example(airl_warehouse SMOKE_TEST SMOKE_ARGS --demonstrations 2 --iterations 2 --tests 2)
bitrl_add_example(airl_transfer SMOKE_TEST SMOKE_ARGS --demonstrations 5 --iterations 3 --seeds 1)
