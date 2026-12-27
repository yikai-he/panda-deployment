# Opti and GPU startup. Sourcing this file alone has no side effects.
load_opti_config() {
    if [[ -f "$PROJECT/configs/local/opti.env" ]]; then
        source "$PROJECT/configs/local/opti.env"
    fi
}

load_opti_ros() {
    load_opti_config
    export ROS_MASTER_URI="${ROS_MASTER_URI:?Set ROS_MASTER_URI on Opti}"
    export ROS_IP="${ROS_IP:?Set ROS_IP on Opti}"
    source /opt/ros/noetic/setup.bash
    unset ROS_HOSTNAME ROS_IPV6
    if [[ $1 == hardware ]]; then
        source "$HOME/yxt/catkin_ws/devel/setup.bash"
        export ROS_PACKAGE_PATH="$PROJECT:$ROS_PACKAGE_PATH"
    fi
}

lab_error() {
    printf '%s: %s\n' "${LAB_LAUNCHER:-${0##*/}}" "$*" >&2
    exit 1
}

load_lab_config() {
    local config="$PROJECT/configs/local/lab.env" mode
    [[ -f $config ]] || lab_error "Missing $config. See docs/DAILY_STARTUP.md for first-time setup."
    [[ -r $config && -O $config && ! -L $config && ! -L ${config%/*} ]] ||
        lab_error "Use a readable, user-owned lab.env in configs/local (no symlinks): $config"
    mode=$(/usr/bin/stat -c '%a' -- "$config") || lab_error "Cannot inspect $config"
    (( (8#$mode & 022) == 0 )) || lab_error "Remove group/other write permission from $config."
    # shellcheck source=/dev/null
    source "$config" || lab_error "Could not load $config"
    require_absolute LAB_ROOT "${LAB_ROOT:-}"
    [[ -d $LAB_ROOT ]] || lab_error "LAB_ROOT does not exist: $LAB_ROOT"
}

require_absolute() {
    [[ $2 == /* ]] || lab_error "Set $1 to an absolute path in configs/local/lab.env."
}

require_realsense_serial() {
    local name=$1 serial=$2 model=$3 LC_ALL=C
    if [[ $model == l515 ]]; then
        [[ $serial =~ ^[A-Za-z0-9]+$ && $serial =~ [0-9] ]] ||
            lab_error "Set $name to the actual L515 serial (ASCII letters and digits, with at least one digit)."
    else
        [[ $serial =~ ^[0-9]+$ ]] || lab_error "Set $name to the actual D455 serial (digits only)."
    fi
}

prepare_state_directory() {
    local operation=$1 path='' part mode
    local -a parts
    require_absolute ROS_STATE_DIR "${ROS_STATE_DIR:-}"
    ROS_STATE_DIR=$(/usr/bin/realpath -ms -- "$ROS_STATE_DIR") || lab_error "Invalid ROS_STATE_DIR"
    [[ $ROS_STATE_DIR != / ]] || lab_error "ROS_STATE_DIR must be a private subdirectory."
    IFS=/ read -r -a parts <<< "${ROS_STATE_DIR#/}"
    for part in "${parts[@]}"; do
        path+="/$part"
        [[ ! -L $path ]] || lab_error "ROS_STATE_DIR must not traverse symlinks: $path"
        if [[ ! -e $path ]]; then
            [[ $operation == create ]] || lab_error "No IPC directory at $ROS_STATE_DIR. Start scripts/start_ros_reader.sh first."
            # Another launch may have created the directory concurrently.
            /usr/bin/mkdir -m 700 -- "$path" || [[ -d $path ]] || lab_error "Cannot create $path"
        fi
        [[ -d $path && ! -L $path ]] || lab_error "Expected a real directory at $path"
        mode=$(/usr/bin/stat -c '%a' -- "$path") || lab_error "Cannot inspect $path"
        if (( (8#$mode & 0002) && !(8#$mode & 01000) )); then
            lab_error "ROS_STATE_DIR must not traverse a world-writable directory without a sticky bit: $path"
        fi
    done
    [[ -O $ROS_STATE_DIR && -r $ROS_STATE_DIR && -w $ROS_STATE_DIR && -x $ROS_STATE_DIR ]] &&
        (( (8#$mode & 077) == 0 )) || lab_error "ROS_STATE_DIR must be owned by you and private (0700): $ROS_STATE_DIR"
}
