Overloading and load distribution are still a major safety concern in Bangladesh water transport industry.
The crew's visual judgement is their main line of defense against an increasing risk. This project is a
preliminary version of a Smart Ferry Boarding, Load Balance and Safety control system that uses an
Arduino Mega to continuously monitor the ferry’s load, load position, hull tilt and waterline depth. Four
load cells, an MPU6050 gyroscope acceleration sensor and four waterline sensors are installed at the
corners. Instead of depending on a single sensor threshold these values are combined into an individual
risk categorization by cross checking two separate load imbalance measurements which are weight based
and depth based. The system automatically stops boarding, closes a servo actuated barrier and uses a
standard limiting switch to confirm the barriers actual location before allowing it to reopen when a
threatening state arises. If the sensor disagrees, a connection drop or a power fail, the system
automatically defaults to a safe state because of its own specific fail safe mechanism. Manual override
and emergency stops are fully controlled by the operator. 
