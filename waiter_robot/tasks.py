DESTINATIONS = {
    "kitchen": "target_kitchen",
    "table 1": "target_table_1",
    "table 2": "target_table_2",
    "table 3": "target_table_3",
    "table 4": "target_table_4"

}

# Scripts live in main.py now.
# Script1 = [
#     'table 1',
#     'kitchen',
#     'table 1'
# ]

def get_destination(data,destination):
    if destination not in DESTINATIONS:
        raise ValueError("Unknown destination")
    site_name = DESTINATIONS[destination]
    return data.site(site_name).xpos[:2].copy()

def get_script(script):
    """Check every stop is a known destination, then hand back the list of names."""
    for destination in script:
        if destination not in DESTINATIONS:
            raise ValueError(f"Unknown destination: {destination}")
    return list(script)
