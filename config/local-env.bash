# Source in each Bash terminal after sourcing the ROS workspace (same-host profile).
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/fastdds-local.xml"
export OPENCV_FOR_THREADS_NUM=1
export OPENBLAS_NUM_THREADS=1
