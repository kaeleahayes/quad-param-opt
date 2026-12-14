# quad-param-opt
Code and documentation for quadcopter rotor drag parameter optimization

### Creating graphics from report
To generate the graphics included in the project final report, assuming you have some recent version of MATLAB installed:
1. Clone the repository to your machine
2. Open the repository root folder in MATLAB
3. Run setup_repo.m.
4. Run parameter_optimization_script.m to obtain the three main 'results' plots (Figures 2 and 3).
5. Run horizon_length_sweep.m to get the two 'average over horizon sweep' plots (Figure 4). This one will take a while to due to the quantity of optimization problems being run.

### Processing flight data
After recording required flight data, store the resulting rosbag in raw_flight_data. The script parse_rosbag.py reads the topics from the rosbag and reformats the data into .csv files usable by the parameter optimization code.

Processing ROSBAG data:
1. source ~/[QUADCOPTER_WS]/install/setup.bash to get any custom message types
2. python3 parse_rosbag.py raw_flight_data/[ROSBAG_FOLDER] -o processed_data/[SUBDIRECTORY_NAME]

Once the flight data has been parsed into .csv files, further processing is required to convert them into a form easily used in MATLAB. 

Processing .csv data:
1. Open repository root in MATLAB
2. Open /processed_data
3. In trial_parser.m, change the trialName string to match the trial name from the previous processing step.
4. Run trial_parser.m for each .csv file to be parsed.
