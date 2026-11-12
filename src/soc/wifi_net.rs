//! A tiny network backend behind the emulated Wi-Fi: it answers the
//! Ethernet frames the console sends so the console can bring its
//! interface all the way up and obtain an IP.
//!
//! Handled so far: ARP (the gateway's hardware address) and DHCP (a fixed
//! lease). That is enough for the console to get an address and a default
//! route; TCP/UDP to the outside needs a host bridge on top of this.
//!
//! Addresses: the emulator is the gateway `10.13.37.1` (hardware address
//! `GATEWAY_MAC`), hands the console `10.13.37.16`, a /24, with itself as
//! router and DNS.

/// The gateway / DHCP server address and the lease it hands out.
const GATEWAY_IP: [u8; 4] = [10, 13, 37, 1];
const CLIENT_IP: [u8; 4] = [10, 13, 37, 16];
const NETMASK: [u8; 4] = [255, 255, 255, 0];
/// The gateway's hardware address (the fake AP's BSSID).
pub const GATEWAY_MAC: [u8; 6] = [0x02, 0x53, 0x4c, 0x4c, 0x45, 0x01];

const ETHERTYPE_ARP: u16 = 0x0806;
const ETHERTYPE_IPV4: u16 = 0x0800;

/// Answer one Ethernet frame from the console; returns the reply frame, if
/// any. `client_mac` is learnt from the frames and reused as the lease's
/// target.
pub fn handle_frame(frame: &[u8]) -> Option<Vec<u8>> {
    if frame.len() < 14 {
        return None;
    }
    let ethertype = u16::from_be_bytes([frame[12], frame[13]]);
    let src_mac: [u8; 6] = frame[6..12].try_into().unwrap();
    match ethertype {
        ETHERTYPE_ARP => arp_reply(&frame[14..], src_mac),
        ETHERTYPE_IPV4 => ipv4(&frame[14..], src_mac),
        _ => None,
    }
}

/// An Ethernet header from the gateway to `dst`.
fn eth(dst: [u8; 6], ethertype: u16) -> Vec<u8> {
    let mut f = Vec::new();
    f.extend_from_slice(&dst);
    f.extend_from_slice(&GATEWAY_MAC);
    f.extend_from_slice(&ethertype.to_be_bytes());
    f
}

/// Reply to an ARP request for the gateway's address.
fn arp_reply(arp: &[u8], src_mac: [u8; 6]) -> Option<Vec<u8>> {
    // htype=1 ethernet, ptype=0x0800, hlen=6, plen=4, op=1 request.
    if arp.len() < 28 || arp[6..8] != [0, 1] {
        return None;
    }
    let sender_ha: [u8; 6] = arp[8..14].try_into().unwrap();
    let sender_ip: [u8; 4] = arp[14..18].try_into().unwrap();
    let target_ip: [u8; 4] = arp[24..28].try_into().unwrap();
    if target_ip != GATEWAY_IP {
        return None;
    }
    let mut f = eth(src_mac, ETHERTYPE_ARP);
    f.extend_from_slice(&[0, 1]); // htype ethernet
    f.extend_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    f.extend_from_slice(&[6, 4, 0, 2]); // hlen, plen, op=reply
    f.extend_from_slice(&GATEWAY_MAC);
    f.extend_from_slice(&GATEWAY_IP);
    f.extend_from_slice(&sender_ha);
    f.extend_from_slice(&sender_ip);
    Some(f)
}

/// The internet checksum (one's-complement sum of 16-bit words).
fn checksum(data: &[u8]) -> u16 {
    let mut sum = 0u32;
    let mut i = 0;
    while i + 1 < data.len() {
        sum += u16::from_be_bytes([data[i], data[i + 1]]) as u32;
        i += 2;
    }
    if i < data.len() {
        sum += (data[i] as u32) << 8;
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}

fn ipv4(ip: &[u8], src_mac: [u8; 6]) -> Option<Vec<u8>> {
    if ip.len() < 20 {
        return None;
    }
    let ihl = (ip[0] & 0xf) as usize * 4;
    let proto = ip[9];
    let payload = ip.get(ihl..)?;
    // UDP 68 -> 67 is DHCP.
    if proto == 17 && payload.len() >= 8 {
        let dport = u16::from_be_bytes([payload[2], payload[3]]);
        if dport == 67 {
            return dhcp_reply(&payload[8..], src_mac);
        }
    }
    None
}

/// Wrap `udp_payload` (from gateway:`sport` to broadcast:`dport`) in UDP +
/// IPv4 + Ethernet (broadcast), with checksums.
fn udp_broadcast(sport: u16, dport: u16, udp_payload: &[u8]) -> Vec<u8> {
    let udp_len = 8 + udp_payload.len();
    let mut udp = Vec::with_capacity(udp_len);
    udp.extend_from_slice(&sport.to_be_bytes());
    udp.extend_from_slice(&dport.to_be_bytes());
    udp.extend_from_slice(&(udp_len as u16).to_be_bytes());
    udp.extend_from_slice(&[0, 0]); // checksum optional (0) for IPv4 UDP
    udp.extend_from_slice(udp_payload);

    let total = 20 + udp_len;
    let mut iph = vec![
        0x45, 0x00, // version/IHL, DSCP
        (total >> 8) as u8, total as u8,
        0, 0, 0, 0, // id, flags
        64, 17, 0, 0, // ttl, proto UDP, checksum
    ];
    iph.extend_from_slice(&GATEWAY_IP);
    iph.extend_from_slice(&[255, 255, 255, 255]); // broadcast
    let c = checksum(&iph);
    iph[10..12].copy_from_slice(&c.to_be_bytes());

    let mut f = eth([0xff; 6], ETHERTYPE_IPV4);
    f.extend_from_slice(&iph);
    f.extend_from_slice(&udp);
    f
}

/// Answer a DHCP DISCOVER or REQUEST with an OFFER or ACK: the fixed lease.
fn dhcp_reply(dhcp: &[u8], _src_mac: [u8; 6]) -> Option<Vec<u8>> {
    // BOOTP: op(1) must be a request; xid at 4; chaddr at 28.
    if dhcp.len() < 240 || dhcp[0] != 1 || dhcp[236..240] != [0x63, 0x82, 0x53, 0x63] {
        return None;
    }
    let xid = &dhcp[4..8];
    let chaddr = &dhcp[28..44];
    // The requested message type (option 53).
    let mut msg_type = 0u8;
    let mut i = 240;
    while i + 1 < dhcp.len() {
        let (opt, len) = (dhcp[i], dhcp[i + 1] as usize);
        if opt == 255 {
            break;
        }
        if opt == 53 && len >= 1 {
            msg_type = dhcp[i + 2];
        }
        i += 2 + len;
    }
    // DISCOVER(1) -> OFFER(2); REQUEST(3) -> ACK(5).
    let reply_type = match msg_type {
        1 => 2,
        3 => 5,
        _ => return None,
    };

    let mut b = vec![0u8; 240];
    b[0] = 2; // BOOTREPLY
    b[1] = 1; // ethernet
    b[2] = 6; // hlen
    b[4..8].copy_from_slice(xid);
    b[16..20].copy_from_slice(&CLIENT_IP); // yiaddr
    b[20..24].copy_from_slice(&GATEWAY_IP); // siaddr (next server)
    b[28..44].copy_from_slice(chaddr);
    b[236..240].copy_from_slice(&[0x63, 0x82, 0x53, 0x63]); // magic cookie
    // Options: message type, server id, lease time, netmask, router, DNS.
    b.extend_from_slice(&[53, 1, reply_type]);
    b.extend_from_slice(&[54, 4]);
    b.extend_from_slice(&GATEWAY_IP);
    b.extend_from_slice(&[51, 4, 0, 0x01, 0x51, 0x80]); // lease 86400 s
    b.extend_from_slice(&[1, 4]);
    b.extend_from_slice(&NETMASK);
    b.extend_from_slice(&[3, 4]);
    b.extend_from_slice(&GATEWAY_IP); // router
    b.extend_from_slice(&[6, 4]);
    b.extend_from_slice(&GATEWAY_IP); // DNS
    b.push(255);

    Some(udp_broadcast(67, 68, &b))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eth_frame(ethertype: u16, payload: &[u8]) -> Vec<u8> {
        let mut f = vec![0xff; 6];
        f.extend_from_slice(&[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]); // client mac
        f.extend_from_slice(&ethertype.to_be_bytes());
        f.extend_from_slice(payload);
        f
    }

    #[test]
    fn arp_for_the_gateway_is_answered() {
        let mut arp = vec![0, 1];
        arp.extend_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
        arp.extend_from_slice(&[6, 4, 0, 1]); // request
        arp.extend_from_slice(&[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]); // sender ha
        arp.extend_from_slice(&CLIENT_IP); // sender ip
        arp.extend_from_slice(&[0; 6]); // target ha
        arp.extend_from_slice(&GATEWAY_IP); // target ip
        let reply = handle_frame(&eth_frame(ETHERTYPE_ARP, &arp)).expect("arp reply");
        assert_eq!(u16::from_be_bytes([reply[12], reply[13]]), ETHERTYPE_ARP);
        assert_eq!(&reply[14 + 8..14 + 14], &GATEWAY_MAC); // sender ha in reply
        assert_eq!(&reply[14 + 14..14 + 18], &GATEWAY_IP);
        assert_eq!(&reply[0..6], &[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]); // to the client
    }

    #[test]
    fn dhcp_discover_gets_an_offer() {
        let mut d = vec![0u8; 240];
        d[0] = 1; // request
        d[4..8].copy_from_slice(&[0xde, 0xad, 0xbe, 0xef]); // xid
        d[28..34].copy_from_slice(&[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]);
        d[236..240].copy_from_slice(&[0x63, 0x82, 0x53, 0x63]);
        d.extend_from_slice(&[53, 1, 1, 255]); // DISCOVER
        // UDP 68 -> 67.
        let mut udp = vec![0, 68, 0, 67, 0, 0, 0, 0];
        udp.extend_from_slice(&d);
        // IPv4 header.
        let total = 20 + udp.len();
        let mut ip = vec![0x45, 0, (total >> 8) as u8, total as u8, 0, 0, 0, 0, 64, 17, 0, 0];
        ip.extend_from_slice(&[0, 0, 0, 0]);
        ip.extend_from_slice(&[255, 255, 255, 255]);
        ip.extend_from_slice(&udp);
        let reply = handle_frame(&eth_frame(ETHERTYPE_IPV4, &ip)).expect("dhcp offer");
        // yiaddr is the client lease; option 53 is OFFER (2).
        let dhcp = &reply[14 + 20 + 8..];
        assert_eq!(&dhcp[16..20], &CLIENT_IP);
        assert_eq!(dhcp[0], 2); // BOOTREPLY
        assert!(dhcp[240..].windows(3).any(|w| w == [53, 1, 2]));
    }
}
