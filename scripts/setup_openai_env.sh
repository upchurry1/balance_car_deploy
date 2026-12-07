#!/bin/bash

# Interactive helper to add OPENAI_API_KEY to ~/.bashrc safely
set -e

if [ -z "$1" ]; then
  read -p "Paste your OpenAI API key (it will not be shown): " -r API_KEY
else
  API_KEY="$1"
fi

if [ -z "$API_KEY" ]; then
  echo "No API key provided. Exiting."
  exit 1
fi

# Ensure .bashrc exists
touch ~/.bashrc

# Remove any existing OPENAI_API_KEY lines
sed -i.bak '/OPENAI_API_KEY=/d' ~/.bashrc || true

# Append the export line
printf "\n# Added by setup_openai_env.sh\nexport OPENAI_API_KEY=\"%s\"\n" "$API_KEY" >> ~/.bashrc

# Apply immediately for current shell
export OPENAI_API_KEY="$API_KEY"

echo "OPENAI_API_KEY set in ~/.bashrc and exported for this session."

echo "If you're using a different shell (zsh/fish) add the variable to your shell config file instead." 
