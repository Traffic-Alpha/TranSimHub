"""
对分段转向概率进行平滑插值并可视化
"""

from tshub.scenario.demand import interpolate_values, plot_interpolation

turn_def = [0.25, 0.5, 0.4, 0.7, 0.4, 0.5]
intervals = [10, 10, 10, 15, 10, 15]
smooth_turn_def = interpolate_values(values=turn_def, intervals=intervals)
print(smooth_turn_def)
plot_interpolation(values=turn_def, intervals=intervals, smooth_values=smooth_turn_def)
