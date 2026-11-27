# Topic and service names of serial_ping_pkg, relative to the robot namespace.
# {beacon} is a beacon name, {unit} a surface unit name, {modem_id} a three-digit
# modem id. Fill them with .format(...) at the call site.

string ACOUSTIC_TELEMETRY_TOPIC = 'acoustic_telemetry' # std_msgs/String, acoustic_cmd_node -> beacon start/stop
string WARA_PS_SENSOR_ACOUSTIC_TOPIC = 'waraps/sensor/acoustic' # std_msgs/String, JSON contact document
string SOUND_VELOCITY_TOPIC = 'smarc/sound_velocity' # std_msgs/Float64, m/s
string ACOUSTIC_COMMAND_SERVICE = 'acoustic_command' # serial_ping_interfaces/AcousticCommand, acoustic_cmd_node
string ACOUSTIC_ABORT_SERVICE = 'acoustic_abort' # serial_ping_interfaces/AcousticAbort, acoustic_cmd_node

string OWTT_BEACON_RANGE_TOPIC = 'owtt_beacon/{beacon}/range' # std_msgs/Float32, m, surface unit
string OWTT_BEACON_TELEMETRY_TOPIC = 'owtt_beacon/{beacon}/telemetry' # std_msgs/String, JSON of the decoded beacon telemetry
string OWTT_BEACON_ESTIMATE_TOPIC = 'owtt_beacon/{beacon}/estimate' # sensor_msgs/NavSatFix, inference fix
string OWTT_BEACON_ESTIMATE_ALT_TOPIC = 'owtt_beacon/{beacon}/estimate_alt' # sensor_msgs/NavSatFix, two-receiver mirror fix
string OWTT_BEACON_REPORTED_TOPIC = 'owtt_beacon/{beacon}/reported' # sensor_msgs/NavSatFix, beacon's own GPS from telemetry
string OWTT_BEACON_RECEIVER_TOPIC = 'owtt_beacon/{beacon}/receiver/{unit}' # sensor_msgs/NavSatFix, surface unit GPS
string OWTT_BEACON_START_SERVICE = 'owtt_beacon/{beacon}/start' # std_srvs/Trigger
string OWTT_BEACON_STOP_SERVICE = 'owtt_beacon/{beacon}/stop' # std_srvs/Trigger

string OWTT_LEADER_LATLON_TOPIC = 'owtt/m{modem_id}/latlon' # geographic_msgs/GeoPoint (or NavSatFix), leader modem position
string OWTT_LEADER_RANGE_TOPIC = 'owtt/m{modem_id}/range' # std_msgs/Float32, m, follower to leader
