#!/bin/bash
# Usage: SELF_IP=192.168.1.177 PEER_IPS="192.168.1.121,192.168.1.153,192.168.1.XXX" \
#        ./render_fastdds.sh /opt/config/fastdds_unicast.xml
set -euo pipefail

OUT_FILE="${1:-/opt/config/fastdds_unicast.xml}"
SELF_IP="${SELF_IP:?Set SELF_IP to this machine's LAN IP}"
PEER_IPS="${PEER_IPS:?Set PEER_IPS to a comma-separated list of ALL machine IPs (including self)}"

{
  echo '<?xml version="1.0" encoding="UTF-8" ?>'
  echo '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
  echo '  <participant profile_name="unicast_participant" is_default_profile="true">'
  echo '    <rtps>'
  echo '      <builtin>'
  echo '        <metatrafficUnicastLocatorList>'
  echo "          <locator><udpv4><address>${SELF_IP}</address></udpv4></locator>"
  echo '        </metatrafficUnicastLocatorList>'
  echo '        <initialPeersList>'
  IFS=',' read -ra IPS <<< "${PEER_IPS}"
  for ip in "${IPS[@]}"; do
    ip_trimmed="$(echo "${ip}" | xargs)"
    echo "          <locator><udpv4><address>${ip_trimmed}</address></udpv4></locator>"
  done
  echo '        </initialPeersList>'
  echo '      </builtin>'
  echo '    </rtps>'
  echo '  </participant>'
  echo '</profiles>'
} > "${OUT_FILE}"

echo "[render_fastdds] wrote ${OUT_FILE} (self=${SELF_IP}, peers=${PEER_IPS})"
