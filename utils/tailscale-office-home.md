# Office Remote Access and VS Code AI Setup

## Connection layout

```text
Home Mac → Tailscale → Office Windows PC → office private servers
```

## 1. Office Windows configuration

Both computers must belong to the same office-approved Tailscale network.

In Administrator PowerShell, identify the Tailscale and office Ethernet interface indexes:

```powershell
Get-NetIPInterface -AddressFamily IPv4 | Format-Table InterfaceIndex, InterfaceAlias, ConnectionState, Forwarding
```

If forwarding is not already enabled, replace the placeholders with the actual indexes:

```powershell
Set-NetIPInterface -InterfaceIndex <TAILSCALE_INDEX> -AddressFamily IPv4 -Forwarding Enabled

Set-NetIPInterface -InterfaceIndex <ETHERNET_INDEX> -AddressFamily IPv4 -Forwarding Enabled
```

Advertise the approved office subnet routes:

```powershell
tailscale set --advertise-routes=10.72.0.0/13,10.224.0.0/16,10.36.0.0/16 --unattended
```

In the Tailscale admin console:
- https://console.tailscale.com/admin/machines
- Approve the advertised routes for the Windows PC.
- Permit only authorized users/devices and required service ports through grants/ACLs.
- Coordinate firewall and routing changes with IT.

### Optional: advertise the office PC as an exit node

1. With IT approval, open the Tailscale tray menu on the office Windows PC and select **Exit node → Run exit node**. Leave the existing subnet routes enabled.
2. In [Tailscale Machines](https://console.tailscale.com/admin/machines), find the Windows PC, select **Edit exit node**, enable **Allow exit node routing**, and save. Copy the PC's full MagicDNS name for the Surge setting below.
3. If the tailnet uses custom grants or ACLs, verify that the **Surge Tailscale node** is allowed to use the exit node. For internet egress, grant only the approved public destinations and ports; use `autogroup:internet` only if broader internet access is intended. Exit-node approval is separate from route approval and access to private subnets.

Keep the subnet routes for private office services. An exit node provides a default route; it does not replace subnet approval or private-service access controls.

### Example ACL policy (addresses redacted)

Merge these entries into the existing `acls` array in the Tailscale access-control policy; do not overwrite unrelated policy settings. Replace the placeholders with approved addresses before saving:

```json
{
	"acls": [
		{
			"action": "accept",
			"src": ["<HOME_MAC_TAILSCALE_IP>"],
			"dst": [
				"<OFFICE_WINDOWS_TAILSCALE_IP>:*",
				"<OFFICE_AI_SUBNET_CIDR>:*",
				"<OFFICE_SSH_HOST_IP>/32:*"
			]
		},
		{
			"action": "accept",
			"src": ["*"],
			"proto": "1",
			"dst": ["*:*"]
		}
	]
}
```

- `<HOME_MAC_TAILSCALE_IP>`: the Mac's current Tailscale IPv4 address.
- `<OFFICE_WINDOWS_TAILSCALE_IP>`: the Windows PC's current Tailscale IPv4 address.
- `<OFFICE_AI_SUBNET_CIDR>`: the approved AI network prefix, including its CIDR mask.
- `<OFFICE_SSH_HOST_IP>`: the additional office SSH server's IPv4 address, without a CIDR mask.

The first entry allows the Mac to access all ports on the Windows PC and the listed office destinations. Access to Windows itself (such as RDP on TCP 3389) is separate from access to its advertised subnets. For least privilege, replace `:*` with the required service ports.

The second entry allows IPv4 ICMP (`proto: "1"`) from any source to any destination matched by the policy. It is broader than a Mac-to-office-only rule; retain it only if approved by IT. It does not grant TCP/UDP access.

ACL permissions do not approve subnet routes, enable Windows RDP, or override Windows Firewall. Device re-registration can change Tailscale IP addresses, requiring updates to these IP-based rules.

## 2. Home Mac Tailscale client configuration

### GUI app option

Connect using the Tailscale Mac app. The app variants normally accept approved subnet routes automatically. Closing the settings window leaves the connection running.

### CLI-only option (current setup)

Install the command-line client and daemon:

```bash
brew install --formula tailscale
```

Start the daemon as a system service that also starts at boot, before login:

```bash
sudo brew services start tailscale
```

Connect and explicitly accept the subnet routes advertised by Windows:

```bash
sudo "$(brew --prefix)/bin/tailscale" up --accept-routes
```

Follow the authentication URL if prompted. Using the Homebrew binary explicitly avoids accidentally invoking an alias for the GUI app. This installation may register as a new device with a different Tailscale IP and require administrator approval.

Verify the boot service and connection:

```bash
sudo brew services list
"$(brew --prefix)/bin/tailscale" status
```

The service should show `started` with user `root`. Authentication and route preferences persist; `tailscale up` does not need to run at every boot. Enter administrator passwords only directly in Terminal.

To stop the boot service:

```bash
sudo brew services stop tailscale
```

### Route and connectivity verification

```bash
route -n get 10.x.x.x
```

The office destinations should use the Tailscale tunnel interface (`utun` number can change). Confirm private HTTPS access independently of DNS and HTTP proxies.

## 3. Surge configuration

### Option A: use the standalone Mac Tailscale client

Add this rule to the existing `[Rule]` section before broader proxy rules and `FINAL`. `DIRECT` uses the routes installed by the Mac's Tailscale client.

```ini
IP-CIDR,10.x.x.x/16,DIRECT,no-resolve
```

### Option B: use Surge's `TS` policy with the office exit node

In the profile that defines `TS = tailscale, section-name=tailnet`, add the following line to the existing `[Tailscale tailnet]` section. Replace the example hostname with the Windows PC's full MagicDNS name. For a managed profile, update the source and refresh it in Surge instead of editing the `.managed` cache.

```ini
exit-node = office-windows.example-tailnet.ts.net
```

Keep existing rules that select `TS` and any working office `dns-server` setting. Only requests assigned to `TS` can use this exit node; Surge does not change the Mac's default route. More-specific Tailscale subnet routes take precedence. The `DIRECT` example above does not select `TS`.

After refreshing the profile, check `surge-cli proxy-runtime-status TS` for the selected exit node and use `surge-cli rule explain <office-hostname>` to confirm the hostname selects `TS`. Test an approved destination end to end; a selected exit node alone does not establish that the destination is reachable. To stop using the exit node without removing subnet access, set `exit-node = none`.

## 4. AI DNS and connectivity checks

### Surge hostname mapping

Add this entry to the existing `[Host]` section of the Surge profile (create the section if absent):

```ini
[Host]
api.x.com = 10.x.x.x
```

Add an explicit domain rule before broader proxy rules and `FINAL` in the existing `[Rule]` section:

```ini
DOMAIN,api.x.com,DIRECT
```

Surge resolves the hostname to the private IP for connections it handles. `DIRECT` uses macOS routing, including the approved Tailscale subnet route; it does not bypass Tailscale. `use-local-host-item-for-proxy` is not required for a `DIRECT` connection.

### System-wide hosts mapping

For applications resolving the hostname outside Surge, use a temporary Mac hosts override. Both mappings can coexist; keep their IP addresses consistent. Neither mapping creates a Tailscale route.

Edit `/etc/hosts`:

```bash
sudo nano /etc/hosts
```

Add one working address:

```text
10.x.x.x api.x.com
```

Flush DNS:

```bash
sudo dscacheutil -flushcache
sudo killall -HUP mDNSResponder
```

This pins one server and does not provide automatic failover. Remove the temporary entry once proper DNS is configured.

## 5. vs code AI config

```json
// < xxx > customize parts
{
	"name": "<CUSTOM_PROVIDER>",
	"vendor": "customendpoint",
	"apiKey": "<${input:chat.lm.secret.REDACTED}>",
	"apiType": "responses",
	"models": [
		{
			"id": "<MODEL_ID_1>",
			"name": "<MODEL_NAME_1>",
			"url": "<https://api.example.com/v1>",
			"toolCalling": true,
			"vision": false,
			"maxInputTokens": 872000,
			"maxOutputTokens": 128000
		}
	]
}
//  1M context = 872000 + 128000
```

## Reference

[Tailscale subnet-router documentation](https://tailscale.com/docs/features/subnet-routers)
