# Writes a fake Flight recording of a space shot. No GUI. Besides itself
# (and flight_attitude.h beside it) it reads only the decoding module's
# geodesy (../fake_simulation_decoding), for the pad.
add_executable(fake_recording_simulation
    "${CMAKE_CURRENT_SOURCE_DIR}/fake_recording_simulation.cpp"
)
target_include_directories(fake_recording_simulation PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../fake_simulation_decoding"
)
target_link_libraries(fake_recording_simulation PRIVATE maeva_core)
# Beside NewMaeva.exe, and run from the project root as it is, so the
# default output/ path is the one recordings go to.
set_target_properties(fake_recording_simulation PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
