# gnome-terminal --tab --title 'Discov' -- bash -ic "fastdds discovery --server-id 0"
gnome-terminal --tab --title 'Discov' -- bash -ic "unset FASTDDS_BUILTIN_TRANSPORTS; fastdds discovery --server-id 0 -t 192.168.0.84 -q 12345"
gnome-terminal --tab --title 'XRCE' -- bash -ic "MicroXRCEAgent udp4 -p 8888"
gnome-terminal --tab --title 'QGC' -- bash -ic "./Software/QGroundControl-x86_64.AppImage"
gnome-terminal --tab --title 'RViz' -- bash -ic "rviz2"

# fastdds discovery --server-id 1 -t 192.168.0.84 -q 12345

# ros2 run rqt_graph rqt_graph
