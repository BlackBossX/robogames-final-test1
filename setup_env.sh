#!/bin/bash

echo "========================================="
echo "Building Local Python Environment..."
echo "========================================="

# Create a local virtual environment named 'venv'
python3 -m venv venv

# Activate the virtual environment
source venv/bin/activate

# Upgrade pip
pip install --upgrade pip

# Install all the required packages locally into 'venv'
pip install -r requirements.txt

echo ""
echo "========================================="
echo "Environment setup complete!"
echo ""
echo "To use this environment, you MUST run this command in your terminal before running your test scripts:"
echo ""
echo "    source venv/bin/activate"
echo ""
echo "Then you can run your tests like normal, e.g.:"
echo "    python testCode/test_follow_red_line.py"
echo "========================================="