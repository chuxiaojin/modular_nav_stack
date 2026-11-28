cmake_minimum_required(VERSION 3.16)

if(NOT DEFINED DEMO_EXECUTABLE OR NOT IS_ABSOLUTE "${DEMO_EXECUTABLE}"
   OR NOT EXISTS "${DEMO_EXECUTABLE}")
    message(FATAL_ERROR "DEMO_EXECUTABLE must point to the built demo")
endif()
get_filename_component(build_dir "${DEMO_EXECUTABLE}" DIRECTORY)
set(output_dir "${build_dir}/demo output contract")
file(REMOVE_RECURSE "${output_dir}")
file(MAKE_DIRECTORY "${output_dir}")

execute_process(
    COMMAND "${DEMO_EXECUTABLE}" --heuristic obstacle --output-dir "${output_dir}"
    RESULT_VARIABLE result
    OUTPUT_VARIABLE stdout
    ERROR_VARIABLE stderr)
if(NOT result STREQUAL "0")
    message(FATAL_ERROR "Demo exited ${result}: ${stdout}${stderr}")
endif()
foreach(filename IN ITEMS map.csv path.csv summary.txt)
    if(NOT EXISTS "${output_dir}/${filename}")
        message(FATAL_ERROR "Demo did not export ${filename}: ${stdout}${stderr}")
    endif()
endforeach()

file(READ "${output_dir}/map.csv" map_text)
if(map_text MATCHES "\n\n")
    message(FATAL_ERROR "map.csv contains a blank row")
endif()
file(STRINGS "${output_dir}/map.csv" map_lines)
list(LENGTH map_lines map_line_count)
if(NOT map_line_count EQUAL 25)
    message(FATAL_ERROR "map.csv must have one header and 24 rows, got ${map_line_count} lines")
endif()
list(POP_FRONT map_lines map_header)
if(NOT map_header STREQUAL "# width=30,height=24,resolution=0.5,origin_x=0,origin_y=0")
    message(FATAL_ERROR "Unexpected map.csv header: ${map_header}")
endif()

set(y 0)
foreach(row IN LISTS map_lines)
    if(NOT row MATCHES "^[012](,[012])*$")
        message(FATAL_ERROR "Map row ${y} must contain comma-separated cell states")
    endif()
    string(REPLACE "," ";" cells "${row}")
    list(LENGTH cells width)
    if(NOT width EQUAL 30)
        message(FATAL_ERROR "Map row ${y} has ${width} cells, expected 30")
    endif()
    set(x 0)
    foreach(cell IN LISTS cells)
        set(expected_cell 0)
        if(x EQUAL 0 OR x EQUAL 29 OR y EQUAL 0 OR y EQUAL 23
           OR (x EQUAL 15 AND (y LESS 16 OR y GREATER 20)))
            set(expected_cell 1)
        endif()
        if(NOT cell STREQUAL "${expected_cell}")
            message(FATAL_ERROR "Map cell (${x},${y}) is '${cell}', expected ${expected_cell}")
        endif()
        math(EXPR x "${x} + 1")
    endforeach()
    math(EXPR y "${y} + 1")
endforeach()

file(STRINGS "${output_dir}/path.csv" path_lines)
list(LENGTH path_lines path_line_count)
if(path_line_count LESS 3)
    message(FATAL_ERROR "path.csv must have a header and at least two data rows")
endif()
list(POP_FRONT path_lines path_header)
if(NOT path_header STREQUAL "x,y,yaw,direction,steering_angle,accumulated_length")
    message(FATAL_ERROR "Unexpected path.csv header: ${path_header}")
endif()
set(number "-?[0-9]+(\\.[0-9]+)?([eE][-+]?[0-9]+)?")
foreach(row IN LISTS path_lines)
    string(REPLACE "," ";" fields "${row}")
    list(LENGTH fields field_count)
    if(NOT field_count EQUAL 6 OR row MATCHES ";")
        message(FATAL_ERROR "Malformed path.csv data row: ${row}")
    endif()
    list(GET fields 3 direction)
    if(NOT direction MATCHES "^(-1|0|1)$")
        message(FATAL_ERROR "Invalid path direction: ${direction}")
    endif()
    list(REMOVE_AT fields 3)
    foreach(value IN LISTS fields)
        if(NOT value MATCHES "^${number}$")
            message(FATAL_ERROR "Invalid number in path.csv data row: ${row}")
        endif()
    endforeach()
endforeach()

file(READ "${output_dir}/summary.txt" summary)
string(CONCAT summary "\n" "${summary}" "\n")
foreach(key IN ITEMS
        status path_points path_length planning_time_ms expanded_nodes reverse_distance
        gear_switch_count goal_position_error goal_yaw_error
        map_width map_height map_resolution map_origin_x map_origin_y
        start_x start_y start_yaw goal_x goal_y goal_yaw
        vehicle_wheelbase vehicle_width vehicle_front_overhang vehicle_rear_overhang
        vehicle_max_steering_angle theta_bins steering_fractions primitive_length
        max_body_point_motion safety_margin position_tolerance yaw_tolerance
        cost_weight_reverse cost_weight_steering cost_weight_gear_switch cost_weight_steering_change
        max_expansions max_planning_time_ns unknown_is_obstacle heuristic_type heuristic)
    if(NOT summary MATCHES "\n${key}=[^\r\n]+\r?\n")
        message(FATAL_ERROR "summary.txt is missing a value for ${key}")
    endif()
endforeach()
if(NOT summary MATCHES "\nmessage=[^\r\n]*\r?\n")
    message(FATAL_ERROR "summary.txt is missing the message key")
endif()
if(NOT summary MATCHES "\nstatus=SUCCESS\r?\n")
    message(FATAL_ERROR "summary.txt did not report SUCCESS")
endif()
if(NOT summary MATCHES "\nheuristic=obstacle\r?\n" OR NOT summary MATCHES "\nheuristic_type=obstacle\r?\n")
    message(FATAL_ERROR "summary.txt did not report the selected obstacle heuristic")
endif()
math(EXPR path_points "${path_line_count} - 1")
if(NOT summary MATCHES "\npath_points=${path_points}\r?\n")
    message(FATAL_ERROR "summary.txt path_points does not match path.csv")
endif()

execute_process(
    COMMAND "${DEMO_EXECUTABLE}" --output-dir "${output_dir}" --heuristic invalid
    RESULT_VARIABLE result
    ERROR_VARIABLE stderr)
if(NOT result STREQUAL "2" OR stderr STREQUAL "")
    message(FATAL_ERROR "Invalid heuristic must exit 2 with a diagnostic, got ${result}: ${stderr}")
endif()
