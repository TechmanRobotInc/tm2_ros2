#!/bin/bash
###########################################################################################
# Script Name: test_ask_write_item.sh
# 
# SPDX-FileCopyrightText: Copyright (c) 2026, TECHMAN ROBOT INC.
# SPDX-FileContributor: yh.wang
# SPDX-License-Identifier: BSD-3-Clause
# 
# Description: This script demonstrates how to call ask_item/write_item services and monitor
# Test to monitor some parameters (e.g., Project_Run, Project_Pause, Robot_State...).
# In Bash directory path and execute this bash. [key-in] shell cmd $ bash test_ask_write_item.sh
###########################################################################################

# --- Environment Check ---
if ! command -v ros2 &> /dev/null; then
    echo "[ERROR] 'ros2' command not found. Please source your ROS 2 workspace first." >&2
    exit 1
fi

# --- Configuration Constants ---
WAIT_INTERVAL=1  # Execution delay in seconds between service calls
MAX_LOOPS=3      # Total number of loop iterations

# --- Signal Handling (Ctrl+C Interruption) ---
handle_ctrl_c() {
    echo -e "\n\n[INFO] Ctrl+C detected! Gracefully exiting the test suite..."
    exit 130
}

trap handle_ctrl_c SIGINT SIGTERM

# --- Helper Functions ---

call_write_item() {
    local id="$1"
    local item="$2"
    local value="$3"
    
    echo "Test: WriteItem request to ${item} (ID: ${id}, Value: ${value}) ..."
    ros2 service call /write_item tm_msgs/srv/WriteItem "{id: '${id}', item: '${item}', value: '${value}'}"
    post_action_wait
}

call_ask_item() {
    local id="$1"
    local item="$2"
    local wait_time="${3:-1.0}"
    
    echo "Test: AskItem request to ${item} (ID: ${id}) ..."
    ros2 service call /ask_item tm_msgs/srv/AskItem "{id: '${id}', item: '${item}', wait_time: ${wait_time}}"
    post_action_wait
}

post_action_wait() {
    echo ""
    echo "Waiting for ${WAIT_INTERVAL} second(s)..."
    sleep "${WAIT_INTERVAL}"
    echo ""
}

# --- Main Test Sequence Loop ---

echo "===================================================="
echo " Starting TM Robot Service Test Loop (Total: ${MAX_LOOPS} times)"
echo " Press [Ctrl+C] at any time to abort the test suite safely."
echo "===================================================="
echo ""

for ((i=1; i<=MAX_LOOPS; i++)); do
    echo "----------------------------------------"
    echo "  [Iteration $i / ${MAX_LOOPS}]"
    echo "----------------------------------------"
    
    call_write_item "1" "Stick_PlayPause" "1"
    call_ask_item "1" "Project_Run"
    call_write_item "1" "Stick_PlayPause" "1"
    call_ask_item "2" "Project_Run"
    call_ask_item "1" "Project_Pause"
    call_ask_item "20" "Project_Run"
    call_write_item "1" "Stick_PlayPause" "0"
    call_ask_item "1" "Project_Pause"
    
    echo "Finished Iteration $i."
    echo ""
done

echo "===================================================="
echo " All ${MAX_LOOPS} iterations completed successfully!"
echo "===================================================="
