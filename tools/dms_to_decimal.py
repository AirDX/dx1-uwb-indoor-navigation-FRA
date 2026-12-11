"""Convert a site's GPS coordinates from degrees-minutes-seconds to decimal degrees.

Use it to fill original_lat / original_lon in firmware/main_board_uwb_gps/main_board_uwb_gps.ino.
Requires: pip install dms2dec
"""
from dms2dec.dms_convert import dms2dec

# Example coordinates (replace with the surveyed origin of your UWB frame)
print("Latitude:", dms2dec('''48°51'29.5"N'''))
print("Longitude:", dms2dec('''2°17'40.2"E'''))
