import paramiko, sys, re

# ANSI escape sequences for colors and formatting
RESET = "\033[0m"         # Reset to default formatting
BOLD = "\033[1m"          # Bold text
GREEN = "\033[92m"        # Green text for success
RED = "\033[91m"          # Red text for error
YELLOW = "\033[93m"       # Yellow text for warning
CYAN = "\033[96m"         # Cyan text for information
MAGENTA = "\033[95m"      # Magenta text (used for displaying host file contents)

# Functions for formatted output
def print_info(message):
    """Prints an informational message in cyan."""
    print(f"{CYAN}[INFO]{RESET} {message}")

def print_success(message):
    """Prints a success message in green."""
    print(f"{GREEN}[SUCCESS]{RESET} {message}")

def print_warning(message):
    """Prints a warning message in yellow."""
    print(f"{YELLOW}[WARNING]{RESET} {message}")

def print_error(message):
    """Prints an error message in red."""
    print(f"{RED}[ERROR]{RESET} {message}")

def is_valid_hostname(hostname):
    """
    ensures that each segment
    - contains at least one character and a maximum of 63 characters
    - consists only of allowed characters
    - doesn't begin or end with a hyphen.
    It also avoids double negatives (not disallowed), and if hostname ends in a ., that's OK, too. 
    It will (and should) fail if hostname ends in more than one dot.
    """
    if len(hostname) > 255:
        return False
    if hostname[-1] == ".":
        hostname = hostname[:-1] # strip exactly one dot from the right, if present
    allowed = re.compile("(?!-)[A-Z\d-]{1,63}(?<!-)$", re.IGNORECASE)
    return all(allowed.match(x) for x in hostname.split("."))

def update_hosts_on_all_hosts(file_path, mode="full"):
    """
    This function reads a file with host information, enumerates over each host, 
    and remotely connects via SSH to modify the /etc/hosts file. It also modifies 
    the hostname if necessary, and handles incremental or full updates based on 
    the specified mode.
    
    Args:
        file_path (str): Path to the file containing host information.
        mode (str): The mode of operation, either 'full' or 'incremental'.
    """
    # Read the host info from the file
    with open(file_path, 'r') as file:
        hosts_info = [line.strip().split() for line in file]


    all_hosts_entries = []
    # Validate each line to ensure the expected number of elements
    for i, host in enumerate(hosts_info):
        if len(host) not in [4, 5]:  # Should have 4 or 5 elements (with 'X' flag being optional)
            print_error(f"Invalid entry format on line {i + 1}: {host}. Skipping this entry.")
            continue  # Skip this entry if it doesn't match the expected format
        else:
            if not is_valid_hostname(hosts_info[i][1]):
                print_error(f"Invalid hostname format on line {i + 1}: {host}. Skipping this entry.")
                continue  # Skip this entry if it doesn't match the expected format
            # 把所有的hostname转成小写
            hosts_info[i][1] = hosts_info[i][1].lower() 
            all_hosts_entries.append(f"{host[0]} {host[1]}")
    print_info(all_hosts_entries)

    # Keep a copy of the original file content to modify later
    file_content = []
    with open(file_path, 'r') as file:
        file_content = file.readlines()

    # Print starting information with mode details
    print_info(f"Starting process in '{mode}' mode...\n")
    
    # Loop through each host entry in the file
    for index, current_host in enumerate(hosts_info):
        # If the host was previously marked as 'X' (failed connection), handle it accordingly
        if len(current_host) == 5 and current_host[4] == 'X':
            is_marked_as_failed = True
            remote_ip, expected_hostname, username, password, _ = current_host
            print_warning(f"Host {expected_hostname} ({remote_ip}) marked as failed previously.")
        elif len(current_host) == 4:
            is_marked_as_failed = False
            remote_ip, expected_hostname, username, password = current_host
        else:
            print_error(f"Skipping invalid entry on line {index + 1}: {current_host}")
            continue

        # If in incremental mode, skip hosts not marked as failed
        if mode == "incremental" and not is_marked_as_failed:
            print_info(f"Skipping {expected_hostname} ({remote_ip}) - not marked as failed.\n")
            continue

        # Print host information before processing
        print_info(f"Processing host: {BOLD}{expected_hostname} ({remote_ip}){RESET}")

        # Build the list of hosts entries to update in /etc/hosts for this host
        hosts_entries = all_hosts_entries[:index] + all_hosts_entries[index+1:]

        # Initialize SSH client
        ssh = paramiko.SSHClient()
        ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        

        # Flag to track whether any operation fails for the current host
        host_operation_failed = False

        try:
            # Connect to the remote host via SSH
            print_info(f"Connecting to {expected_hostname} ({remote_ip})...")
            ssh.connect(remote_ip, username=username, password=password,timeout=5)

            # Retrieve the current hostname from the host
            stdin, stdout, stderr = ssh.exec_command("hostname")
            current_hostname = stdout.read().decode().strip()

            # If the current hostname doesn't match the expected one, update it
            if current_hostname != expected_hostname:
                print_info(f"Current hostname is '{YELLOW}{current_hostname}{RESET}', changing it to '{GREEN}{expected_hostname}{RESET}'...")
                set_hostname_command = f"sudo -S -p '' hostnamectl set-hostname {expected_hostname}"
                stdin, stdout, stderr = ssh.exec_command(set_hostname_command)
                stdin.write(password + "\n")  # Provide the password for sudo
                stdin.flush()

                # Capture error output
                error_output = stderr.read().decode().strip()
                if error_output:
                    print_error(f"Error while changing hostname: {error_output}")
                    host_operation_failed = True
                    continue  # Stop further operations on this host if 127.0.1.1 update fails
                else:
                    print_success(f"Hostname changed to '{expected_hostname}' successfully.")
            else:
                print_info(f"Hostname is already '{expected_hostname}', no need to change.")

            # Ensure the 127.0.1.1 entry points to the expected hostname in /etc/hosts
            print_info(f"Ensuring 127.0.1.1 points to {expected_hostname} in /etc/hosts...")
            tmp_file = '~/zju/hosts'

            command = (
                f"mkdir -p zju && cp /etc/hosts {tmp_file} && "
                f"sed -i '/^127.0.1.1/d' {tmp_file} && "
                f"echo '127.0.1.1 {expected_hostname}' | tee -a {tmp_file}"
            )
            stdin, stdout, stderr = ssh.exec_command(command)


            # Capture error output from updating 127.0.1.1 entry
            error_output = stderr.read().decode().strip()
            if error_output:
                print_error(f"Error while updating 127.0.1.1 entry: {error_output}")
                host_operation_failed = True
                continue  # Stop further operations on this host if 127.0.1.1 update fails
            else:
                print_success(f"127.0.1.1 entry updated successfully.")

            # Update the /etc/hosts file with other hosts' entries
            print_info(f"Updating /etc/hosts with other hosts' entries...")
            for entry in hosts_entries:
                ip, hostname = entry.split()
                command = (
                    f"sed -i '/\\b{hostname}\\b/d' {tmp_file} && "
                    f"sed -i '/\\b{ip}\\b/d' {tmp_file} && "
                    f"echo '{entry}' | tee -a {tmp_file}"
                )
                
                stdin, stdout, stderr = ssh.exec_command(command)

                # Capture error output from updating each host entry
                error_output = stderr.read().decode().strip()
                if error_output:
                    print_error(f"Error while updating entry for {hostname}: {error_output}")
                    host_operation_failed = True
                    continue  # Stop further operations on this host if any entry update fails
                else:
                    print_success(f"Updated entry: {GREEN}{entry}{RESET}")

            command = f"sudo -S -p '' cp {tmp_file} /etc/hosts "
            stdin, stdout, stderr = ssh.exec_command(command)
            stdin.write(password + "\n")  # Provide the password for sudo
            stdin.flush()
            # Capture error output
            error_output = stderr.read().decode().strip()
            if error_output:
                print_error(f"Error while cp {tmp_file} /etc/hosts: {error_output}")
                host_operation_failed = True
                continue  # Stop further operations on this host if 127.0.1.1 update fails
            else:
                print_success(f"/etc/hosts is changed successfully.")

            # If no errors occurred, remove the 'X' flag for this host in the file
            if not host_operation_failed:
                if is_marked_as_failed:
                    print_success(f"Successfully connected to {expected_hostname} ({remote_ip}), removing 'X' flag.")
                file_content[index] = " ".join(current_host[:4]) + "\n"

                # Display the updated /etc/hosts content from the remote host
                print_info(f"Fetching /etc/hosts content from {expected_hostname} ({remote_ip})...")
                stdin, stdout, stderr = ssh.exec_command("cat /etc/hosts")
                etc_hosts_content = stdout.read().decode()
                print(f"{MAGENTA}/etc/hosts content on {expected_hostname} ({remote_ip}):{RESET}\n{etc_hosts_content}")

        except Exception as e:
            # Handle SSH connection errors and mark the host as failed
            print_error(f"Failed to connect to {expected_hostname} ({remote_ip}). Error: {str(e)}")
            host_operation_failed = True

        finally:
            # Mark the host as 'X' (failed) if any operation failed
            if host_operation_failed:
                file_content[index] = " ".join(current_host[:4]) + " X\n"
                print_warning(f"Marked {expected_hostname} ({remote_ip}) as failed ('X' flag).")
            ssh.close()
            print("\n" + "-" * 40 + "\n")

    # Write back the modified file content (updated 'X' flags)
    with open(file_path, 'w') as file:
        file.writelines(file_content)

    print_info("Process completed.")

# Entry point for the script
if __name__ == "__main__":
    if len(sys.argv) < 3:
        print_error("Usage: python set_all_hostnames.py <file_path> <mode>")
        print_error("Mode can be either 'full' or 'incremental'.")
        sys.exit(1)

    file_path = sys.argv[1]
    mode = sys.argv[2].lower()
    update_hosts_on_all_hosts(file_path, mode)
    