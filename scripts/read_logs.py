import sys

log_path = '/mnt/c/Users/HP/.gemini/antigravity-ide/brain/4dba1e6e-b2c0-4719-8d11-ec521222c0dd/.system_generated/tasks/task-257.log'

try:
    with open(log_path, 'r') as f:
        lines = f.readlines()
except Exception as e:
    print(f"Error opening log: {e}")
    sys.exit(1)

filtered = [l.strip() for l in lines if any(k in l for k in ['changed from', 'SelectTarget', 'ResumePatrol', 'Target detected in SEARCH', 'timed out'])]

print("--- OBSERVED MISSION STATE TRANSITIONS ---")
for line in filtered:
    print(line)
