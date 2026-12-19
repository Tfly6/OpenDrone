# Experimental Data

Download the [experimental data archive](../../OpenDrone_experimental_data.zip) and extract it. The dataset contains per-trial results, measured signals, experimental configurations, analysis scripts and Gazebo world definitions.

From the extracted archive directory, run:

```bash
python3 verify_data.py
```

Python 3.8 or later is sufficient. See the README in the archive for its contents, measurement conventions, analysis commands and access to raw ROS bag recordings.

The synthetic examples in `samples/` provide a quick check of basic tracking-error calculations. From the paper experiment code directory, run:

```bash
python3 verify_example.py
```

For instructions on running new experiments or analyzing raw recordings, see [the experiment code guide](README.md).
