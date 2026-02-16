
import json

INPUT_FILE = "incident_log.jsonl"
OUTPUT_FILE = "incident_log.json"

def main():
    entries = []
    try:
        with open(INPUT_FILE, "r") as f:
            for line in f:
                if line.strip():
                    try:
                        entries.append(json.loads(line))
                    except json.JSONDecodeError:
                        print(f"Skipping invalid line: {line[:50]}...")
    except FileNotFoundError:
        print(f"File {INPUT_FILE} not found.")
        return

    with open(OUTPUT_FILE, "w") as f:
        json.dump(entries, f, indent=2)
    
    print(f"Converted {len(entries)} entries to {OUTPUT_FILE}")

if __name__ == "__main__":
    main()
