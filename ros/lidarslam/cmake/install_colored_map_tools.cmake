# Install the Python helpers of tools/colored_map and tools/gaussian_splatting
# into one directory.
#
# tools/gaussian_splatting also holds deprecation shims for modules that moved
# to tools/colored_map.  They load ../colored_map/<name>, which does not exist
# in the install prefix, so a name present in both is installed from
# colored_map only.  Installing both let the file times decide: CMake keeps the
# first file when the two have the same time and overwrites it otherwise.
function(lidarslam_install_colored_map_tools tools_dir destination)
  file(
    GLOB _moved
    RELATIVE ${tools_dir}/colored_map
    CONFIGURE_DEPENDS
    ${tools_dir}/colored_map/*.py
  )
  set(_exclude_shims)
  foreach(_name IN LISTS _moved)
    list(APPEND _exclude_shims PATTERN "${_name}" EXCLUDE)
  endforeach()
  install(
    DIRECTORY ${tools_dir}/colored_map/
    DESTINATION ${destination}
    FILES_MATCHING
    PATTERN "*.py"
  )
  install(
    DIRECTORY ${tools_dir}/gaussian_splatting/
    DESTINATION ${destination}
    FILES_MATCHING
    PATTERN "*.py"
    ${_exclude_shims}
  )
endfunction()
