# Demo map

`basic_demo` generates a 30 × 24 occupancy grid at 0.5 m resolution with its
origin at (0, 0). The grid has an occupied border and a wall at cell column 15
with an opening at rows 16 through 20, inclusive. The executable writes the
map to `map.csv` in the selected output directory (`demo-output` by default).

The first line is `# width=30,height=24,resolution=0.5,origin_x=0,origin_y=0`.
The following 24 lines each contain 30 comma-separated integer cell values.
Rows start at `y=0` and increase upward from the lower-left origin, with each
row ordered by increasing `x`. A value of `0` means free, `1` means occupied,
and `2` means unknown.
