//! A message a channel accepted is dropped at the latest with its receiver,
//! with other senders alive too, and one whose send was under way when the
//! receiver ended goes back to its sender. The send here is stalled as it gets
//! the memory for its message; until then it is not begun, and holds up nobody.

use std::future::pending;
use std::sync::mpsc::{RecvError, RecvTimeoutError};
use std::thread::JoinHandle;

use alloc_count::stall::{Gate, wait_for};
use epics_libcom_rs::runtime::sync::mpsc;
use epics_libcom_rs::runtime::task::{BlockingBridge, block_on_sync};
use fact_budget::FACT_BUDGET;
use mpsc::error::TryRecvError;

/// Some of these sends come before the stalled one, and some after the end.
const SENDS: usize = 64;

/// Its answer is the drop of the sender.
struct Question {
    _answer: std::sync::mpsc::Sender<()>,
    _weight: [u8; 64],
}

/// The sending half of either channel.
trait Asks: Clone + Send + 'static {
    fn takes(&self, question: Question) -> bool;
    fn ended(&self) -> bool;
}

impl Asks for mpsc::UnboundedSender<Question> {
    fn takes(&self, question: Question) -> bool {
        self.send(question).is_ok()
    }
    fn ended(&self) -> bool {
        self.is_closed()
    }
}

impl Asks for mpsc::Sender<Question> {
    fn takes(&self, question: Question) -> bool {
        let sent = block_on_sync(self.send(question));
        sent.expect("the asking thread may wait").is_ok()
    }
    fn ended(&self) -> bool {
        self.is_closed()
    }
}

/// How many sends come before the stalled one.
const BEFORE: usize = 17;

struct Asked {
    gate: &'static Gate,
    answers: Vec<std::sync::mpsc::Receiver<()>>,
    /// How many sends the channel took.
    sender: JoinHandle<usize>,
}

/// [`SENDS`] questions from another thread, which is stalled in one of them.
fn ask(tx: &impl Asks) -> Asked {
    let gate = Gate::leaked();
    let (questions, answers): (Vec<_>, Vec<_>) = (0..SENDS)
        .map(|_| {
            let (answer, waiter) = std::sync::mpsc::channel();
            let question = Question {
                _answer: answer,
                _weight: [0; 64],
            };
            (question, waiter)
        })
        .unzip();
    let tx = tx.clone();
    let sender = std::thread::spawn(move || {
        let send = |(n, question)| {
            if n == BEFORE {
                gate.arm_this_thread(size_of::<Question>());
            }
            usize::from(tx.takes(question))
        };
        questions.into_iter().enumerate().map(send).sum()
    });
    gate.wait_stalled("no send allocated");
    Asked {
        gate,
        answers,
        sender,
    }
}

impl Asked {
    /// Let the stalled send go on once the receiver is ending, and return how
    /// many sends the channel took.
    fn all_answered(self, tx: &impl Asks) -> usize {
        wait_for(|| tx.ended(), "the receiver never ended");
        self.gate.release();
        for (n, answer) in self.answers.iter().enumerate() {
            assert_eq!(
                answer.recv_timeout(FACT_BUDGET),
                Err(RecvTimeoutError::Disconnected),
                "question {n} was never answered"
            );
        }
        self.sender.join().unwrap()
    }
}

#[test]
fn when_the_receiver_is_dropped() {
    let (tx, rx) = mpsc::unbounded_channel();
    let asked = ask(&tx);
    let end = std::thread::spawn(move || drop(rx));
    asked.all_answered(&tx);
    end.join().unwrap();
}

#[test]
fn when_a_bounded_receiver_is_dropped() {
    let (tx, rx) = mpsc::channel(SENDS);
    let asked = ask(&tx);
    let end = std::thread::spawn(move || drop(rx));
    let accepted = asked.all_answered(&tx);
    end.join().unwrap();
    assert!(accepted < SENDS, "no send came after the end");
}

#[test]
fn when_the_receivers_thread_panics() {
    let (tx, rx) = mpsc::unbounded_channel();
    let asked = ask(&tx);
    let end = std::thread::spawn(move || {
        let _rx = rx;
        panic!("the receiver's loop panics, as the test means it to");
    });
    asked.all_answered(&tx);
    end.join().unwrap_err();
}

#[test]
fn when_the_receiver_takes_what_is_left() {
    let (tx, mut rx) = mpsc::unbounded_channel();
    let asked = ask(&tx);
    let end = std::thread::spawn(move || {
        rx.close();
        std::iter::from_fn(|| rx.blocking_recv()).count()
    });
    let accepted = asked.all_answered(&tx);
    assert_eq!(end.join().unwrap(), accepted);
    assert!(accepted < SENDS, "no send came after the end");
}

/// The end is on the worker that dropped the task. It never receives, so the
/// questions are still in the queue.
#[epics_macros_rs::epics_test]
async fn when_the_receivers_task_is_aborted() {
    let (tx, rx) = mpsc::unbounded_channel();
    let asked = ask(&tx);
    let task = BlockingBridge::capture().spawn(async move {
        let _rx = rx;
        pending::<()>().await;
    });
    let answered = std::thread::spawn(move || asked.all_answered(&tx));
    task.abort();
    task.await.unwrap_err();
    answered.join().unwrap();
}

#[test]
fn a_stalled_send_holds_up_neither_the_receiver_nor_another_sender() {
    let (tx, mut rx) = mpsc::unbounded_channel();
    let asked = ask(&tx);
    let (done, received) = std::sync::mpsc::channel();
    let other = tx.clone();
    let end = std::thread::spawn(move || {
        let before = std::iter::from_fn(|| rx.try_recv().ok()).count();
        let (answer, waiter) = std::sync::mpsc::channel();
        assert!(other.takes(Question {
            _answer: answer,
            _weight: [0; 64],
        }));
        drop(rx.blocking_recv());
        assert_eq!(waiter.recv(), Err(RecvError));
        assert_eq!(rx.try_recv().err(), Some(TryRecvError::Empty));
        drop(rx);
        done.send(before).unwrap();
    });
    let before = received.recv_timeout(FACT_BUDGET);
    let accepted = asked.all_answered(&tx);
    end.join().unwrap();
    assert_eq!((before, accepted), (Ok(BEFORE), BEFORE));
}
