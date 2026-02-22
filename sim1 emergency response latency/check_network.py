import xml.etree.ElementTree as ET

try:
    tree = ET.parse('v2v.net.xml')
    root = tree.getroot()
    print("\n--- FOUND THESE ROADS ---")
    found = False
    for edge in root.findall('edge'):
        eid = edge.get('id')
        # We ignore 'internal' edges that start with ":" (like junctions)
        if not eid.startswith(":"):
            print(f"Valid Edge ID: {eid}")
            found = True
    
    if not found:
        print("No standard edges found. Did the netgenerate command work?")

except Exception as e:
    print(f"Error reading file: {e}")