# Publish MeraTrack to GitHub

## Repository details

- GitHub owner: `agbani885`
- Repository name: `meratrack-robotics`
- Suggested description: `Sliding-Mode Trajectory Tracking for TurtleBot3 Burger`
- Suggested visibility: Public (unless your course requires a private repository)

## Create the empty GitHub repository

1. Sign in to https://github.com/new
2. Set the repository name to `meratrack-robotics`.
3. Add the description above.
4. Choose Public or Private according to your course requirements.
5. Do **not** initialise it with a README, `.gitignore`, or licence (these are already in this project).
6. Create the repository.

## Upload from your computer

Extract this ZIP. Open Terminal and run these commands from inside the extracted `meratrack-robotics` folder:

```bash
git init
git branch -M main
git add .
git commit -m "Initial MeraTrack project release"
git remote add origin https://github.com/agbani885/meratrack-robotics.git
git push -u origin main
```

GitHub will ask you to authenticate. Use the browser/device sign-in flow or a GitHub Personal Access Token when prompted. **Never send your password or token in this chat.**

## Before making it public

- Check that the source code and experiment data may be shared.
- Check that no Wi-Fi passwords, tokens, private IPs, personal data, or lab credentials are included.
- Confirm that your lecturer permits a public repository.
- Do not claim that Gazebo simulation is included: the README explains that the tracking package does not launch a Gazebo world.
