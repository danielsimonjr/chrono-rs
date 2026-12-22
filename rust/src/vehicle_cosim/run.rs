//! Thread driver: every node in a thread of its own, linked by the group
//! transport of [crate::net] instead of `MPI_COMM_WORLD`. Point-to-point
//! messages travel on the reliable channel of [crate::net::Node::send], so the
//! messages of one sender arrive in order; the census is a group round
//! ([crate::net::Runner::all_gather]).

use super::message::{Mailbox, Message};
use super::{CosimError, Input, Op, Participant};
use crate::net::{Config, Event, LocalHub, Runner};
use std::time::{Duration, Instant};

fn net(_: crate::net::NetError) -> CosimError {
    CosimError::Phase("transport failure")
}

/// Drive one node over a runner: initialization, then `steps` exchanges of
/// `step_size` seconds. `limit` bounds every wait.
pub fn drive<L: crate::net::Link>(
    runner: &mut Runner<L>,
    node: &mut dyn Participant,
    steps: i32,
    step_size: f64,
    limit: Duration,
) -> Result<(), CosimError> {
    let me = node.rank();
    let mut mailbox = Mailbox::default();
    let mut phase =
        |runner: &mut Runner<L>, node: &mut dyn Participant| -> Result<(), CosimError> {
            while let Some(op) = node.poll() {
                match op {
                    Op::Send(m) => {
                        runner.node.send(m.dest, &m.encode()).map_err(net)?;
                        runner.flush();
                    }
                    Op::AllGather(v) => {
                        let round = runner.all_gather(&v.to_le_bytes(), limit).map_err(net)?;
                        let mut all = Vec::with_capacity(round.packets.len());
                        for (_, bytes) in &round.packets {
                            let b: [u8; 4] = bytes
                                .as_slice()
                                .try_into()
                                .map_err(|_| CosimError::Invalid("census packet"))?;
                            all.push(i32::from_le_bytes(b));
                        }
                        node.deliver(Input::Gathered(all))?;
                    }
                    Op::Recv(want) => {
                        let deadline = Instant::now() + limit;
                        let m = loop {
                            while let Some(e) = runner.node.poll_event() {
                                if let Event::Message { from, bytes } = e {
                                    let m = Message::decode(from, me, &bytes)
                                        .ok_or(CosimError::Invalid("frame"))?;
                                    mailbox.push(m);
                                }
                            }
                            if let Some(m) = mailbox.take(&want) {
                                break m;
                            }
                            if Instant::now() > deadline {
                                return Err(CosimError::Phase("receive timed out"));
                            }
                            runner.pump(Duration::from_millis(5)).map_err(net)?;
                        };
                        node.deliver(Input::Message(m))?;
                    }
                }
            }
            Ok(())
        };
    node.initialize()?;
    phase(runner, node)?;
    for step in 0..steps {
        node.synchronize(step, f64::from(step) * step_size)?;
        phase(runner, node)?;
        node.advance(step_size)?;
    }
    // Let the last frames leave before the link goes away.
    runner.barrier(limit).map_err(net)?;
    Ok(())
}

/// Run each node in its own thread over a [LocalHub]. Nodes are given in
/// rank order starting at 0 and come back in that order.
pub fn threads<P: Participant + Send + 'static>(
    nodes: Vec<P>,
    steps: i32,
    step_size: f64,
    limit: Duration,
) -> Result<Vec<P>, CosimError> {
    if nodes
        .iter()
        .enumerate()
        .any(|(i, n)| n.rank() as usize != i)
    {
        return Err(CosimError::Invalid("participants must be in rank order"));
    }
    let ranks: Vec<u32> = (0..nodes.len() as u32).collect();
    let hub = LocalHub::new(1 << 16);
    let handles: Vec<_> = nodes
        .into_iter()
        .map(|mut node| {
            let link = hub.join(node.rank());
            let config = Config::new(node.rank(), ranks.clone());
            std::thread::spawn(move || {
                let link = link.ok_or(CosimError::Invalid("rank joined twice"))?;
                let mut runner = Runner::new(link, config).ok_or(CosimError::Invalid("runner"))?;
                drive(&mut runner, &mut node, steps, step_size, limit)?;
                Ok::<P, CosimError>(node)
            })
        })
        .collect();
    handles
        .into_iter()
        .map(|h| {
            h.join()
                .map_err(|_| CosimError::Phase("node thread panicked"))?
        })
        .collect()
}
