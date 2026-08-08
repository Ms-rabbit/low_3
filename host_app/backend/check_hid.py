import hid

for d in hid.enumerate():
    print(f"VID: {d['vendor_id']:04x} PID: {d['product_id']:04x} | {d.get('manufacturer_string', '')} - {d.get('product_string', '')}")
