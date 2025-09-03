# this script converts a .pos file to a CSV file with timestamp, latitude, longitude, and height
#with UNIX Time


#!/usr/bin/env python3


from datetime import datetime, timezone
import csv

def pos_to_csv(pos_file, csv_file):
    with open(pos_file, 'r') as fin, open(csv_file, 'w', newline='') as fout:
        writer = csv.writer(fout)
        writer.writerow(['timestamp', 'lat', 'lon', 'height'])
        for line in fin:
            if line.startswith('%') or line.strip() == '':
                continue  # skip headers and blank lines
            parts = line.strip().split()
            if len(parts) < 4:
                continue
            date_str = parts[0]
            time_str = parts[1]
            lat = float(parts[2])
            lon = float(parts[3])
            height = float(parts[4])

            # Combine to datetime object
            dt = datetime.strptime(date_str + ' ' + time_str, '%Y/%m/%d %H:%M:%S.%f')
            dt = dt.replace(tzinfo=timezone.utc)
            unix_ts = dt.timestamp()

            writer.writerow([unix_ts, lat, lon, height])

# Example usage

input_path = '/home/leggeed/legged_ws/bags/v01_bustation/RTK_records/03-09/ublox_log_20250903_163651.pos'
output_path = 'rtk_positions.csv'
pos_to_csv(input_path, '/home/leggeed/legged_ws/bags/v01_bustation/RTK_records/03-09/ublox_log_20250903_163651.csv')
