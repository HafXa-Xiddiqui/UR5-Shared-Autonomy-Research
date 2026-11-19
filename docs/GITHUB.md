# GitHub publishing checklist

1. Review code for hardcoded robot addresses, local usernames, hostnames, internal network locations, credentials, or private calibration paths before making a **public** repository. The driver reads `UR5_ROBOT_IP` from a local environment variable and deliberately refuses to launch if it is missing. Do not commit your real value.
2. Check `.gitignore`. It ignores run results, logs, media, colcon artifacts, robot calibration data and local experiment snapshots.
3. Decide whether the project should be private for your student; a private repository is often appropriate until partner permissions and package licensing are clarified.
4. Create a new empty GitHub repository, then from the extracted folder:

```bash
git init
git add .
git status
git commit -m "Initial research repository: UR5, UR7e, shared autonomy"
git branch -M main
git remote add origin <YOUR_GITHUB_REPOSITORY_URL>
git push -u origin main
```

5. Invite the student using GitHub repository access; use feature branches and pull requests, especially for changes under `hardware/`.
6. For Gemini Pro, share `README.md`, `GEMINI.md` and the relevant source file(s) or point Gemini at the cloned repository in an environment that can read it. Gemini does **not automatically access private GitHub repositories** simply because this file exists.

**Security:** Publishing to GitHub provides version control and a remote backup but does not verify safe robot operation or preserve external ROS dependencies; store an additional secure backup where appropriate.
