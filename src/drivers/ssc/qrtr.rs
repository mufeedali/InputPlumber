//! QRTR name-service lookup without libssc: each failed libssc open leaks a
//! QRTR lookup, and retrying through it exhausts the kernel's per-node limit.

use std::mem::size_of;
use std::time::{Duration, Instant};

use nix::libc;

const AF_QIPCRTR: libc::c_int = 42;
const QRTR_PORT_CTRL: u32 = 0xffff_fffe;
const QRTR_TYPE_NEW_SERVER: u32 = 4;
const QRTR_TYPE_NEW_LOOKUP: u32 = 10;

#[repr(C)]
struct SockaddrQrtr {
    sq_family: libc::sa_family_t,
    sq_node: u32,
    sq_port: u32,
}

/// struct qrtr_ctrl_pkt with the server member of its union.
#[repr(C)]
#[derive(Default)]
struct CtrlPkt {
    cmd: u32,
    service: u32,
    instance: u32,
    node: u32,
    port: u32,
}

struct Fd(libc::c_int);

impl Drop for Fd {
    fn drop(&mut self) {
        // SAFETY: the descriptor is owned here and closed once.
        unsafe { libc::close(self.0) };
    }
}

/// True if the name service lists at least one server for `service`.
pub fn service_present(service: u32) -> bool {
    // SAFETY: plain socket calls on a descriptor this function owns; every
    // buffer passed matches the size given with it.
    unsafe {
        let fd = libc::socket(AF_QIPCRTR, libc::SOCK_DGRAM | libc::SOCK_CLOEXEC, 0);
        if fd < 0 {
            return false;
        }
        let fd = Fd(fd);

        let timeout = libc::timeval {
            tv_sec: 1,
            tv_usec: 0,
        };
        if libc::setsockopt(
            fd.0,
            libc::SOL_SOCKET,
            libc::SO_RCVTIMEO,
            &timeout as *const _ as *const libc::c_void,
            size_of::<libc::timeval>() as libc::socklen_t,
        ) < 0
        {
            return false;
        }

        let mut local: SockaddrQrtr = std::mem::zeroed();
        let mut len = size_of::<SockaddrQrtr>() as libc::socklen_t;
        if libc::getsockname(fd.0, &mut local as *mut _ as *mut libc::sockaddr, &mut len) < 0 {
            return false;
        }

        let ctrl = SockaddrQrtr {
            sq_family: AF_QIPCRTR as libc::sa_family_t,
            sq_node: local.sq_node,
            sq_port: QRTR_PORT_CTRL,
        };
        let lookup = CtrlPkt {
            cmd: QRTR_TYPE_NEW_LOOKUP.to_le(),
            service: service.to_le(),
            ..Default::default()
        };
        if libc::sendto(
            fd.0,
            &lookup as *const _ as *const libc::c_void,
            size_of::<CtrlPkt>(),
            0,
            &ctrl as *const _ as *const libc::sockaddr,
            size_of::<SockaddrQrtr>() as libc::socklen_t,
        ) < 0
        {
            return false;
        }

        // The name service answers with one NEW_SERVER per match, then an
        // all-zero NEW_SERVER.
        let deadline = Instant::now() + Duration::from_secs(1);
        while Instant::now() < deadline {
            let mut pkt = CtrlPkt::default();
            let n = libc::recv(
                fd.0,
                &mut pkt as *mut _ as *mut libc::c_void,
                size_of::<CtrlPkt>(),
                0,
            );
            if n < size_of::<CtrlPkt>() as isize {
                return false;
            }
            if u32::from_le(pkt.cmd) != QRTR_TYPE_NEW_SERVER {
                continue;
            }
            if pkt.service == 0 && pkt.instance == 0 && pkt.node == 0 && pkt.port == 0 {
                return false;
            }
            if u32::from_le(pkt.service) == service {
                return true;
            }
        }
        false
    }
}
