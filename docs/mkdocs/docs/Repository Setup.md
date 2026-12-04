# Repository Setup

## Prerequisites

[Git](https://git-scm.com/install/) - Primary Version Control and Configuration Management Tool
 
[GitHub Account](https://github.com/) - Required for Forking, Pushing, Pulling Cloning Repo, etc.

IDE: [VSCode](https://code.visualstudio.com/download), [CLion](https://www.jetbrains.com/clion/), [Eclipse](https://eclipseide.org/), etc.


## Forking & Cloning 

### Forking a New Repository

Navigate to the [Main Repository's Homepage](https://github.com/RTSA-AZ/2025-Racing-the-Sun-Autonomously) and [Fork](https://github.com/RTSA-AZ/2025-Racing-the-Sun-Autonomously/fork) the repository. This will require a GitHub account. Ensure that you are the owner and that the options match your preferences. 

### Granting Permissions to an Existing Repository

1. From the repository's landing page on GitHub, navigate to `Settings`.

2. From the `Settings sidebar`, under `Access`, select `Collaborators and teams`.

3. After verifying, `Add people` or `Remove permissions`. Ensure that the permissions are set to your preferences. A collaborator will need to **accept an email** or **accept the invitation in GitHub** to work within your fork.

### Cloning

This can be done one of two primary ways. On your repository's landing page, select the green `<> Code` dropdown. Under `Clone`, your primary options will be to use `HTTPS` or `SSH`.

#### HTTPS

HTTPS is often used for public-facing repositories and often easy to use.

1. Copy the link under the `HTTPS` tab of `<> Code`.
2. Within the folder you would like to clone in, type in the terminal:

    ```bash
    git clone <repository-link>
    ```

    Replace the repository link with that which was copied from the `<> Code` dropdown. Wait until the repository finishes receiving objects to work within it in your IDE of choice.

#### SSH

SSH functions on devices near-globally in many situations, and practically only requires an internet connection to use, but has an additional pre-step.

1. **On the device cloning the repository**, in a terminal type the command:
    ```bash
    ssh-keygen -t ed25519 -C "your_email@example.com"
    ```
    Replace the email with your email used for GitHub.

    The ssh-keygen will prompt for a save location and password. These may be set up if required, but each can be skipped by pressing `Enter`.

2. Navigate to the storage location of your key, and copy the **entire string** stored in the `.pub` file.

3. In GitHub, navigate to [GitHub SSH and GPG Key Settings](https://github.com/settings/keys). Create a `New SSH key` as an `Authentication Key` with a memorable title. Paste the copied `.pub SSH key` into the `Key` field. `Add new SSH key` when done.

4. **On the device cloning the repository**, copy the value in the `SSH` tab of the `<> Code` dropdown.

    In terminal of the folder of the device you would like to clone to, run:
    `git clone <ssh-clone-string>`
    
    with the `ssh-clone-string` replaced by the value copied earlier. The terminal will prompt for a password, which is the same as what was set earlier in `Step 1`. Press `Enter` if no password was set.

    Wait until the repository finishes receiving objects to work within it in your IDE of choice.
