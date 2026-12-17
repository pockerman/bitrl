# Board games: two-player games solved exactly, the search that plays them, and AlphaZero, which
# learns them by playing itself.
bitrl_add_example(minimax_games SMOKE_TEST SMOKE_ARGS --games 20)
bitrl_add_example(mcts_tic_tac_toe SMOKE_TEST SMOKE_ARGS --max-simulations 20 --games 2 --positions 50)
bitrl_add_example(alphazero_games SMOKE_TEST SMOKE_ARGS --iterations 2 --games 2 --simulations 5 --eval-games 2 --positions 20)
