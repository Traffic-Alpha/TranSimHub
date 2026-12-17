"""
对分段车流量进行平滑插值并可视化
"""

from tshub.scenario.demand import interpolate_values, plot_interpolation

flow = [10, 20, 30, 20, 10]
intervals = [5, 5, 5, 5, 5]
smooth_flow = interpolate_values(values=flow, intervals=intervals)
print(smooth_flow)
plot_interpolation(values=flow, intervals=intervals, smooth_values=smooth_flow)
