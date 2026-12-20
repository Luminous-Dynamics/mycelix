# Mycelix public-domain migration

**Migration status:** planning and source cleanup in progress (2026-12-20).

## Ownership rule

The only public domain currently confirmed as controlled by Luminous Dynamics is **luminousdynamics.io**. All other former domains—including mycelix.net and its subdomains, mycelix.community, mycelix.network and other historic properties—must be treated as unowned and potentially controlled by unrelated parties.

Do not use former domains as application links, redirects, canonical URLs, API endpoints, WebSocket origins, CORS allowlist entries, cookie domains, email destinations, bootstrap nodes or trust anchors. Do not instruct a browser or operator to visit them.

## Proposed hostname map

The second column contains **candidates**, not live hostnames or claims of deployment. A candidate becomes publishable only after the exact application and its dependencies have been deployed, tested and confirmed on that hostname.

| Former hostname / role | Candidate replacement | Gate before use |
|---|---|---|
| mycelix.net protocol/portal | https://luminousdynamics.io/projects/ and GitHub documentation | Organizational pages are the front door, not a protocol gateway |
| mail.mycelix.net (Pulse UI) | mail.luminousdynamics.io | Static UI, token broker, service-worker scope, CSP/CORS, TLS, Holochain WebSocket and real-mode E2E test |
| mail-conductor.* | mail-conductor.luminousdynamics.io | Cloudflare Tunnel WebSocket handshake, Host/Origin policy, authentication and conductor health |
| praxis.mycelix.net | praxis.luminousdynamics.io | Source must build; PWA/service-worker paths, TLS, identity, auth and Holochain connection |
| sensorium.mycelix.net / portal.mycelix.net | sensorium.luminousdynamics.io | Confirm UI, conductor integration, identity, data and API contracts |
| prism.mycelix.net / app.mycelix.net | prism.luminousdynamics.io | Existing .io code reference; verify public routing and exact CORS origins |
| desci.mycelix.net | desci.luminousdynamics.io | API/frontend release, authentication, rate limits and CORS; defaults are local-only until then |
| climate.mycelix.net | climate.luminousdynamics.io | Frontend build, data provenance, API route and DNS smoke tests |
| knowledge.mycelix.net | knowledge.luminousdynamics.io | Deploy app/docs first; do not advertise former demo host |
| energy.mycelix.net | energy.luminousdynamics.io | Verify whether product app or reserved route before DNS creation |
| finance.mycelix.net | finance.luminousdynamics.io | Verify app and data scope; do not expose placeholder route as live |
| governance.mycelix.net | governance.luminousdynamics.io | Existing .io project configuration reference; validate UI, auth and operator boundaries |
| health.mycelix.net | health.luminousdynamics.io | Verify build, privacy controls and health-data handling before public use |
| hearth.mycelix.net | hearth.luminousdynamics.io | Existing .io code reference; validate app build, authentication and user data |
| commons.mycelix.net | commons.luminousdynamics.io | Build and deploy a real Commons UI; do not expose a scaffold |
| identity.mycelix.net | identity.luminousdynamics.io | Threat model, key recovery, DID resolution, credential issuer trust and auth callbacks |
| music.mycelix.net | music.luminousdynamics.io | Existing .io code reference; check assets, identity and app availability |
| marketplace.mycelix.net | marketplace.luminousdynamics.io | Older Vercel setup docs are retired; verify current code, backend and legal/financial scope |
| craft.mycelix.net | craft.luminousdynamics.io | Confirm app build and credential issuer/verifier trust model |
| attribution.mycelix.net | attribution.luminousdynamics.io | Validate UI and receipt/dependency API |
| space.mycelix.net | space.luminousdynamics.io | Confirm project scope and app readiness |
| supplychain.mycelix.net | supplychain.luminousdynamics.io | Confirm provenance UI/API and data boundaries |
| manufacturing.mycelix.net | manufacturing.luminousdynamics.io | Build and deploy a real UI before advertising |
| position.mycelix.net | position.luminousdynamics.io | Confirm whether a maintained app exists |
| workspace.mycelix.net | workspace.luminousdynamics.io | Confirm app is distinct from repository/developer documentation |
| admin.sovereign.mycelix.net | admin.sovereign.luminousdynamics.io | Xenia admin deployment, DID sign-in, device/policy maturity and operator security review |
| signal.mycelix.net | signal.luminousdynamics.io | Signalling server deployment, TLS, abuse controls and WebSocket origin checks |
| docs.mycelix.net | GitHub repository docs; optionally luminousdynamics.io/research/ for organization-wide policy | No docs subdomain until a maintained docs build exists |
| bootstrap.mycelix.net and bootstrap.mycelix.community | bootstrap-*.luminousdynamics.io | Deploy and verify nodes, TLS/DNS and Iroh tickets; compiled defaults stay empty until then |
| mycelix.network / happ.mycelix.network | No hostname chosen | Identify artifact origin and service ownership before choosing a replacement |

## Immediate source changes in this migration

The accompanying branch removes retired Mycelix hosts from public cluster navigation, uses the owned organization project index as a safe temporary destination, removes old .mycelix.net hosts from Prism and DeSci CORS defaults, removes the former Pulse host from browser host selection and desktop CSP, makes Pulse public endpoint verification opt-in and restricted to the candidate mail.luminousdynamics.io, changes current Pulse/Praxis status descriptions so former public hosts are not advertised as live, removes the former hostname from the SDK RTC example, requires an explicitly configured validator bootstrap URL instead of compiling a former-domain default, and replaces the old multi-node public Nginx reverse proxy with a retired HTTP 410 response.

## Host migration is not just DNS

Before activation, review Cloudflare DNS/Tunnel routes, certificates, WebSocket support, exact Origin parsing, CORS, OAuth/OIDC callbacks, DID login, token brokers, cookie scope, CSP connect-src/form-action/worker-src, PWA service-worker scope, Holochain conductor URLs, app authentication, bootstrap peers, API endpoints, IPFS gateways, update channels, signed manifests, monitoring and rollback.

### Special case: Pulse email

The mail domain is not just a website origin. SMTP under luminousdynamics.io requires a separate mail migration: MX, SPF, DKIM, DMARC, PTR/reverse DNS, TLS certificates, abuse/postmaster routing, provider reputation and end-to-end delivery tests. A Pages deployment or Cloudflare web proxy does not migrate SMTP identity. Do not silently replace SMTP HELO/PTR or mailbox addresses with a web hostname.

### Special case: persistent identifiers

Some older documents and exports contain absolute mycelix.net URIs (for example xAPI activity IDs). Those may be persistent identifiers, not ordinary hyperlinks. Do not mass-rewrite them: choose a versioned identifier policy and document equivalence/migration before changing already-issued identifiers.

## Rollout order

1. Remove unowned domains from security allowlists, runtime defaults and public navigation.
2. Build and test the Leptos .io organization site independently of all project applications.
3. Deploy each project UI and backend under a candidate .io host with a preview route.
4. Verify application auth, WebSockets, APIs, CSP/CORS, PWA updates, data and mail dependencies.
5. Create/validate Cloudflare DNS records and Pages/Tunnel routes only for services that pass.
6. Update project README/status pages and external links to verified endpoints.
7. Archive/retire former custom-domain bindings in GitHub Pages and other providers.
8. Monitor the new origin, then remove obsolete configuration after all consumers have migrated.

No old-domain redirect is possible or assumed: Luminous Dynamics no longer controls those domains.