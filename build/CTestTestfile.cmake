# CMake generated Testfile for 
# Source directory: /home/cat/balance_car
# Build directory: /home/cat/balance_car/build
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(balance_core "/home/cat/balance_car/build/balance_core_test" "/home/cat/balance_car/policy/deploy.yaml")
set_tests_properties(balance_core PROPERTIES  _BACKTRACE_TRIPLES "/home/cat/balance_car/CMakeLists.txt;39;add_test;/home/cat/balance_car/CMakeLists.txt;0;")
add_test(policy_dry_run "/home/cat/balance_car/build/balance_car" "--dry-run" "--steps" "6" "--config" "/home/cat/balance_car/deployment.example.yaml")
set_tests_properties(policy_dry_run PROPERTIES  _BACKTRACE_TRIPLES "/home/cat/balance_car/CMakeLists.txt;41;add_test;/home/cat/balance_car/CMakeLists.txt;0;")
add_test(uart_control_simulation "/usr/bin/python3.10" "/home/cat/balance_car/test/uart_control_simulation.py" "/home/cat/balance_car/build/balance_car" "/home/cat/balance_car/policy")
set_tests_properties(uart_control_simulation PROPERTIES  TIMEOUT "15" _BACKTRACE_TRIPLES "/home/cat/balance_car/CMakeLists.txt;45;add_test;/home/cat/balance_car/CMakeLists.txt;0;")
