from tk_visualizer import TkVisualizer

viz = TkVisualizer(rows=20, cols=20)
# choose algorithm and heuristic
viz.algo_var.set('A*')
viz.heur_var.set('MANHATTAN')
viz.density_var.set(0.3)
# apply random obstacles
viz.randomize()
# run search after UI starts
viz.root.after(500, viz.run_search)
viz.start()
