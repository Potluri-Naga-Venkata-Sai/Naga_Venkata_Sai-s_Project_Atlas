import json
import sys
from pathlib import Path

DATA_PATH = Path(__file__).resolve().parent / "handover.json"

def main():
    data = json.loads(DATA_PATH.read_text())
    section = sys.argv[1] if len(sys.argv) > 1 else "all"
    if section == "all":
        print(json.dumps(data, indent=2))
    elif section in data:
        print(json.dumps(data[section], indent=2))
    else:
        print(f"Available sections: {', '.join(data.keys())}")

if __name__ == "__main__":
    main()
