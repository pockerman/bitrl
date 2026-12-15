# Partial observability: environments the agent sees only in part, and what a policy needs to
# act in them.
bitrl_add_example(masked_cart_pole SMOKE_TEST SMOKE_ARGS --generations 20)
bitrl_add_example(tiger SMOKE_TEST SMOKE_ARGS --episodes 50)
bitrl_add_example(t_maze SMOKE_TEST SMOKE_ARGS --generations 20)
bitrl_add_example(hallway SMOKE_TEST SMOKE_ARGS --episodes 50 --expansions 2)
bitrl_add_example(pomcp SMOKE_TEST SMOKE_ARGS --episodes 2 --simulations 100)
bitrl_add_example(recurrent_ppo SMOKE_TEST SMOKE_ARGS --iterations 2)
bitrl_add_example(asymmetric_ppo SMOKE_TEST SMOKE_ARGS --iterations 2)
bitrl_add_example(warehouse_robot SMOKE_TEST SMOKE_ARGS --iterations 2 --tests 2)
bitrl_add_example(chrono_warehouse_robot REQUIRES CHRONO SMOKE_TEST SMOKE_ARGS --iterations 1 --tests 1)
