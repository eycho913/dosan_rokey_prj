import os

brain_dir = "/home/eycho/.gemini/antigravity/brain/"
output_file = "/home/eycho/cobot_ws/src/robot_ppv/all_conversation_logs.txt"

with open(output_file, "w", encoding="utf-8") as outfile:
    for conv_dir in os.listdir(brain_dir):
        log_path = os.path.join(brain_dir, conv_dir, ".system_generated", "logs", "overview.txt")
        if os.path.exists(log_path):
            outfile.write("\n" + "="*50 + "\n")
            outfile.write(f"Conversation ID: {conv_dir}\n")
            outfile.write("="*50 + "\n\n")
            try:
                with open(log_path, "r", encoding="utf-8") as infile:
                    outfile.write(infile.read())
            except Exception as e:
                outfile.write(f"Error reading log: {e}\n")
                
print(f"Logs successfully exported to {output_file}")
