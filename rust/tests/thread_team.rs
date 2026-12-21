use chrono_rs::multicore_math::Operation;
use chrono_rs::parallel::ThreadTeam;

#[test]
fn omp_regions_reproduce_worker_counts_and_ordered_partitions() {
    let rows = include_str!("thread-team.csv")
        .lines()
        .map(|line| {
            line.split(',')
                .map(|v| v.parse::<usize>().unwrap())
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let mut i = 0;
    for (enabled, mut team) in [(0, ThreadTeam::serial()), (1, ThreadTeam::default())] {
        for requested in [1, 2, 3, 5, 8] {
            team.set_num_threads(requested).unwrap();
            assert_eq!(team.caller().thread_num(), 0);
            assert_eq!(team.caller().num_threads(), 1);
            for forced in [None, Some(3)] {
                let actual = team
                    .map(forced, |worker| {
                        let range = worker.partition(37);
                        let sum = range.clone().map(|i| (i + 1) * (i + 1)).sum::<usize>();
                        [
                            enabled,
                            requested,
                            forced.unwrap_or(0),
                            team.max_threads(),
                            worker.num_threads(),
                            worker.thread_num(),
                            range.start,
                            range.end,
                            sum,
                            usize::from(team.num_procs() > 0),
                        ]
                    })
                    .unwrap();
                assert_eq!(actual.len(), rows[i][4]);
                for record in actual {
                    assert_eq!(record.as_slice(), rows[i]);
                    i += 1;
                }
            }
        }
    }
    assert_eq!(i, rows.len());
}

#[test]
fn team_is_local_and_handles_wide_ranges() {
    let mut t = ThreadTeam::default();
    t.set_num_threads(7).unwrap();
    assert!(t.set_num_threads(9).is_none());
    assert!(t.set_num_threads(0).is_none());
    assert!(t.map(Some(0), |_| ()).is_none());
    assert_eq!(t.max_threads(), 7);
    for len in [0, 1, 7, 8, usize::MAX] {
        let a = t.map(None, |w| w.partition(len)).unwrap();
        assert_eq!(a[0].start, 0);
        assert_eq!(a.last().unwrap().end, len);
        for pair in a.windows(2) {
            assert_eq!(pair[0].end, pair[1].start);
        }
    }
    let matrix = [1., 2., 3., 4., 5., 6., 7., 8., 9.].repeat(8193);
    let op = Operation::Transpose;
    assert_eq!(
        op.apply_with_team(t, &matrix, &[]).unwrap(),
        op.apply_serial(&matrix, &[]).unwrap()
    );
}
