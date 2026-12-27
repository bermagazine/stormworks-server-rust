use sw_proto::event::OLD_BODY_MOTION;
use sw_proto::*;

fn every_message() -> Vec<Message> {
    vec![
        Message::Handshake(ClientHandshake {
            name: b"Player One".to_vec(),
            version: PROTOCOL_VERSION.as_bytes().to_vec(),
            password: b"hunter2".to_vec(),
            auth_ticket_hex: b"14000000ABCDEF".to_vec(),
            dlc_flags: 0b101,
        }),
        Message::SetLoaded,
        Message::SetControllingPeer,
        Message::Disconnect,
        Message::FailHandshake(FailHandshake {
            reason: FailReason::ServerFull as u32,
            version: PROTOCOL_VERSION.as_bytes().to_vec(),
        }),
        Message::ServerHandshake(ServerHandshake {
            seed: 0x11223344,
            peer_id: 3,
            dword_18: 77,
            max_players: 32,
            dlc_flags: 6,
            settings: vec![1, 2, 3, 4, 5],
            has_mods: true,
            flag_39: false,
        }),
        Message::SetNetworkTick { tick: 0x89AB_CDEF, dword_14: 0x0123_4567 },
        Message::ConnectedPlayers(vec![
            PlayerEntry { peer_id: 1, name: b"a".to_vec(), flags: [true, false, true] },
            PlayerEntry { peer_id: 2, name: Vec::new(), flags: [false, true, false] },
        ]),
        Message::PlayerDisconnected { peer_id: 9, reason: 2 },
        Message::SetVehicleData(SetVehicleData {
            vehicle_id: 5,
            is_first_spawn: true,
            player_created: false,
            definition: vec![9; 3],
            bins: Vec::new(),
            state: vec![7; 300],
        }),
        Message::UseWorkbench(UseWorkbench {
            peer_id: 4,
            position: core::array::from_fn(|i| i as u8),
            zone_id: 99,
            vehicle: vec![0xAA, 0xBB],
        }),
        Message::RequestSpawnVehicle(RequestSpawnVehicle {
            transform: Transform { pos: [1.5, -2.25, 1e9], rot: [0.5, 0.5, -0.5, 0.5] },
            blob_90: vec![1],
            blob_a0: vec![2, 3],
            str_b0: b"boat".to_vec(),
            raw_d0: [0x5A; 24],
            entries_e8: vec![
                NamedValue { name: b"k1".to_vec(), value: 1 },
                NamedValue { name: b"k2".to_vec(), value: u32::MAX },
            ],
            word_100: 0xBEEF,
            str_c0: b"Error".to_vec(),
            dwords_104: [1, 2, 3, 4],
        }),
        Message::RequestModFileDownload { index: 12, flag_14: true },
        Message::ModFileDownload(ModFileDownload {
            name: b"mod.xml".to_vec(),
            str_20: b"x".to_vec(),
            data: (0..=255).collect(),
        }),
        Message::DownloadsComplete,
        Message::TransformStream(TransformStream {
            tick: 77,
            vehicles: vec![VehicleMotion {
                vehicle_id: 5,
                interval: 5,
                resting: true,
                reference: 1,
                place: ([0.0, 0.6, 0.0, 0.8], [1.5, -2.5, 1e6]),
                others: vec![([0.0, 0.0, 0.0, 1.0], [0.25, 0.5, -0.75])],
            }],
        }),
        // Pool-bearing messages go last: a non-empty pool swallows the rest.
        Message::Request(ClientRequest { peer_id: 2, requests: Requests::default() }),
        Message::Update(Update { tick: 1, delta_ms: 2, events: Pool::default() }),
    ]
}

#[test]
fn every_message_round_trips_in_one_packet() {
    let msgs = every_message();
    assert_eq!(msgs.len(), 18);
    let mut ids: Vec<u32> = msgs.iter().map(Message::id).collect();
    ids.sort_unstable();
    assert_eq!(ids, (1..=18).collect::<Vec<u32>>(), "all 18 ids covered");

    let bytes = encode(&msgs).unwrap();
    let d = decode(&bytes);
    assert!(d.is_clean(), "{:?}", d.stop);
    assert_eq!(d.trailing, 0);
    assert_eq!(d.messages, msgs);
    // Re-encoding reproduces the same bytes.
    assert_eq!(encode(&d.messages).unwrap(), bytes);
}

#[test]
fn every_message_round_trips_alone() {
    for m in every_message() {
        let bytes = encode(std::slice::from_ref(&m)).unwrap();
        let d = decode(&bytes);
        assert!(d.is_clean() && d.trailing == 0, "id {}", m.id());
        assert_eq!(d.messages, vec![m]);
    }
}

#[test]
fn fail_handshake_bytes() {
    let bytes = encode(&[Message::FailHandshake(FailHandshake {
        reason: 2,
        version: b"v1.15.33".to_vec(),
    })])
    .unwrap();
    let mut want = vec![1, 0, 0, 0]; // count
    want.extend([6, 0, 0, 0]); // id
    want.extend([2, 0, 0, 0]); // reason
    want.extend([8, 0]); // u16 string length
    want.extend(b"v1.15.33");
    assert_eq!(bytes, want);
}

#[test]
fn client_handshake_bytes() {
    let bytes = encode(&[Message::Handshake(ClientHandshake {
        name: b"ab".to_vec(),
        version: b"v".to_vec(),
        password: Vec::new(),
        auth_ticket_hex: b"0F".to_vec(),
        dlc_flags: 4,
    })])
    .unwrap();
    assert_eq!(
        bytes,
        [
            1, 0, 0, 0, // count
            1, 0, 0, 0, // id
            2, 0, b'a', b'b', // name
            1, 0, b'v', // version
            0, 0, // password
            2, 0, b'0', b'F', // ticket
            4, 0, 0, 0, // dlc flags
        ]
    );
}

#[test]
fn transform_is_three_f64_then_four_f32() {
    let m = Message::RequestSpawnVehicle(RequestSpawnVehicle {
        transform: Transform { pos: [1.0, 2.0, 3.0], rot: [0.0, 0.0, 0.0, 1.0] },
        ..RequestSpawnVehicle::default()
    });
    let bytes = encode(&[m]).unwrap();
    let body = &bytes[8..];
    assert_eq!(&body[0..8], 1.0f64.to_le_bytes());
    assert_eq!(&body[16..24], 3.0f64.to_le_bytes());
    assert_eq!(&body[24..36], [0u8; 12]);
    assert_eq!(&body[36..40], 1.0f32.to_le_bytes());
}

#[test]
fn defaults_match_the_original_constructors() {
    assert!(ServerHandshake::default().flag_39);
    assert!(!ServerHandshake::default().has_mods);
    assert_eq!(RequestSpawnVehicle::default().str_c0, b"Error");
    assert_eq!(RequestSpawnVehicle::default().transform.rot, [0.0, 0.0, 0.0, 1.0]);
}

#[test]
fn unknown_id_stops_parsing() {
    let mut bytes = vec![3, 0, 0, 0];
    bytes.extend([2, 0, 0, 0]); // set_loaded
    bytes.extend([99, 0, 0, 0]); // unknown
    bytes.extend([5, 0, 0, 0]); // disconnect, never reached
    let d = decode(&bytes);
    assert_eq!(d.messages, vec![Message::SetLoaded]);
    assert_eq!(d.stop, Stop::UnknownId(99));
    assert_eq!(d.trailing, 4);
}

#[test]
fn inflated_count_ends_at_end_of_buffer() {
    let mut bytes = vec![0xFF, 0xFF, 0xFF, 0xFF];
    bytes.extend([17, 0, 0, 0]);
    let d = decode(&bytes);
    assert_eq!(d.messages, vec![Message::DownloadsComplete]);
    assert_eq!(d.stop, Stop::UnknownId(0));
    assert!(d.truncated);
}

#[test]
fn empty_and_garbage_buffers_do_not_panic() {
    assert_eq!(decode(&[]).messages, vec![]);
    assert!(decode(&[1]).truncated);
    for seed in 0u32..2000 {
        let mut x = seed.wrapping_mul(0x9E37_79B9) | 1;
        let len = (seed % 97) as usize;
        let buf: Vec<u8> = (0..len)
            .map(|i| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                // Bias the header towards small counts and valid ids.
                if i == 0 { (x % 4) as u8 } else if i % 4 == 0 { (x % 19) as u8 } else if x % 3 == 0 { 0 } else { x as u8 }
            })
            .collect();
        let d = decode(&buf);
        assert!(d.trailing <= buf.len());
    }
}

#[test]
fn truncated_message_keeps_defaults_and_is_flagged() {
    let full = encode(&[Message::ServerHandshake(ServerHandshake {
        seed: 1,
        peer_id: 2,
        dword_18: 3,
        max_players: 4,
        dlc_flags: 5,
        settings: Vec::new(),
        has_mods: true,
        flag_39: false,
    })])
    .unwrap();
    // Cut after the second u32 of the body.
    let d = decode(&full[..8 + 8]);
    assert!(d.truncated);
    let Message::ServerHandshake(m) = &d.messages[0] else { panic!() };
    assert_eq!((m.seed, m.peer_id, m.dword_18), (1, 2, 0));
    assert!(m.flag_39, "unread flag keeps its constructor default");
}

#[test]
fn non_empty_received_pool_is_kept_opaque_and_ends_the_packet() {
    // Type 1000 does not exist, so the pool cannot be split.
    let update = Message::Update(Update {
        tick: 7,
        delta_ms: 8,
        events: Pool::Items(vec![
            PoolItem { type_id: 1000, body: vec![1, 2, 3, 4] },
            PoolItem { type_id: 88, body: vec![5, 6] },
        ]),
    });
    let bytes = encode(&[Message::SetLoaded, update, Message::DownloadsComplete]).unwrap();
    let d = decode(&bytes);
    assert_eq!(d.stop, Stop::UndecodedPool);
    assert_eq!(d.messages.len(), 2);
    let Message::Update(u) = &d.messages[1] else { panic!() };
    let Pool::Undecoded { count, tail } = &u.events else { panic!() };
    assert_eq!(*count, 2);
    // First item's type, then everything up to the end of the packet.
    assert_eq!(&tail[..4], [0xE8, 3, 0, 0]);
    assert_eq!(&tail[tail.len() - 4..], [17, 0, 0, 0]);
    // Re-encoding what was decoded restores the original bytes, apart from
    // the count header (2 messages decoded out of 3 announced).
    let again = encode(&d.messages).unwrap();
    assert_eq!(again[4..], bytes[4..]);
}

/// Packets captured from real v1.15.26 clients on a live server (from the
/// trace log: header bytes exactly as received).
#[test]
fn packets_seen_from_a_real_client() {
    // The per-frame request with nothing in it, from peer 1.
    let heartbeat = [1, 0, 0, 0, 3, 0, 0, 0, 1, 0, 0, 0, 0, 0];
    let d = decode(&heartbeat);
    assert!(d.is_clean() && d.trailing == 0);
    assert_eq!(d.messages, vec![Message::Request(ClientRequest { peer_id: 1, requests: Requests::default() })]);
    assert_eq!(encode(&d.messages).unwrap(), heartbeat);

    // Right after the handshake reply: "set loaded" plus an empty request,
    // both in one packet, from peer 2.
    let loaded = [2, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 2, 0, 0, 0, 0, 0];
    let d = decode(&loaded);
    assert!(d.is_clean());
    assert_eq!(
        d.messages,
        vec![Message::SetLoaded, Message::Request(ClientRequest { peer_id: 2, requests: Requests::default() })]
    );

    // Then "waiting to spawn": one item of type 46 with an empty body.
    let waiting = [1, 0, 0, 0, 3, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0x2e, 0, 0, 0];
    let d = decode(&waiting);
    assert!(d.is_clean());
    let Message::Request(r) = &d.messages[0] else { panic!() };
    assert_eq!(r.peer_id, 1);
    assert_eq!(r.requests.items, [Request::NotifyWaitingToSpawn]);
    assert_eq!(encode(&d.messages).unwrap(), waiting);

    // A few times a second: voice state, one byte.
    let voice = [1, 0, 0, 0, 3, 0, 0, 0, 1, 0, 1, 0, 0, 0, 4, 0, 0, 0, 0];
    let d = decode(&voice);
    assert!(d.is_clean());
    let Message::Request(r) = &d.messages[0] else { panic!() };
    assert_eq!(r.requests.items, [Request::UpdateVoiceState { active: false }]);
    assert_eq!(encode(&d.messages).unwrap(), voice);

    // Once a second: voice state plus net stats, 43 bytes. Only the first 24
    // bytes of the real packet were captured; the statistics values below
    // are made up, the sizes are the real ones.
    let mut stats = vec![1, 0, 0, 0, 3, 0, 0, 0, 1, 0, 2, 0, 0, 0, 4, 0, 0, 0, 0, 0x34, 0, 0, 0, 0x89];
    stats.extend([0x11; 19]);
    assert_eq!(stats.len(), 43);
    let d = decode(&stats);
    assert!(d.is_clean() && d.trailing == 0);
    let Message::Request(r) = &d.messages[0] else { panic!() };
    assert_eq!(r.requests.items.len(), 2);
    assert_eq!(r.requests.items[1].name(), "set_net_stats");
    assert_eq!(encode(&d.messages).unwrap(), stats);

    // Leaving: a lone "disconnect".
    let bye = [1, 0, 0, 0, 5, 0, 0, 0];
    assert_eq!(decode(&bye).messages, vec![Message::Disconnect]);
}

#[test]
fn unknown_request_type_keeps_the_rest_raw() {
    // Two items: a known one, then type 999 with some body, then (not
    // reachable) another top-level message.
    let mut bytes = vec![2, 0, 0, 0, 3, 0, 0, 0, 7, 0, 2, 0, 0, 0];
    bytes.extend([46, 0, 0, 0]);
    bytes.extend([0xE7, 3, 0, 0, 0xAA, 0xBB]);
    bytes.extend([5, 0, 0, 0]);
    let d = decode(&bytes);
    assert_eq!(d.stop, Stop::UndecodedPool);
    assert_eq!(d.messages.len(), 1);
    let Message::Request(r) = &d.messages[0] else { panic!() };
    assert_eq!(r.peer_id, 7);
    assert_eq!(r.requests.items, [Request::NotifyWaitingToSpawn]);
    let rest = r.requests.rest.as_ref().unwrap();
    assert_eq!((rest.count, rest.first_type()), (1, Some(999)));
    assert_eq!(rest.bytes, [0xE7, 3, 0, 0, 0xAA, 0xBB, 5, 0, 0, 0]);
    // Re-encoding restores everything after the packet's message count.
    assert_eq!(encode(&d.messages).unwrap()[4..], bytes[4..]);
}

#[test]
fn event_bodies_have_the_original_layout() {
    let item = |e: Event| e.to_item().unwrap();
    assert_eq!(item(Event::NotifyReadyToSpawn), PoolItem { type_id: 9, body: vec![] });
    assert_eq!(
        item(Event::SetCurrency { dword_10: 20000, dword_14: 1 }),
        PoolItem { type_id: 98, body: vec![0x20, 0x4E, 0, 0, 1, 0, 0, 0] }
    );
    assert_eq!(item(Event::SetTimeOfDay { value: 0x0102_0304 }), PoolItem { type_id: 87, body: vec![4, 3, 2, 1] });
    assert_eq!(
        item(Event::SetGameDate { dword_10: 1, dword_14: 2, dword_18: 3 }),
        PoolItem { type_id: 88, body: vec![1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0] }
    );
    assert_eq!(
        item(Event::SpawnPlayer { peer_id: 2, object_id: 5, data: vec![9, 9] }),
        PoolItem { type_id: 6, body: vec![2, 0, 5, 0, 0, 0, 2, 0, 0, 0, 9, 9] }
    );
}

#[test]
fn update_with_known_events_does_not_end_the_packet() {
    let events = vec![
        Event::SetCurrency { dword_10: 20000, dword_14: 0 },
        Event::SpawnPlayer { peer_id: 1, object_id: 77, data: vec![1, 2, 3] },
        Event::NotifyReadyToSpawn,
    ];
    let msgs = vec![
        Message::SetNetworkTick { tick: 41, dword_14: 0 },
        Message::Update(Update { tick: 42, delta_ms: 16, events: Pool::from_events(&events).unwrap() }),
        Message::ConnectedPlayers(vec![PlayerEntry { peer_id: 1, name: b"a".to_vec(), flags: [false, true, true] }]),
    ];
    let bytes = encode(&msgs).unwrap();
    // Update on the wire: id, tick, delta, event count, then type + body each.
    assert_eq!(&bytes[16..32], [8, 0, 0, 0, 42, 0, 0, 0, 16, 0, 0, 0, 3, 0, 0, 0]);
    let d = decode(&bytes);
    assert!(d.is_clean() && d.trailing == 0);
    assert_eq!(d.messages, msgs);
    let Message::Update(u) = &d.messages[1] else { panic!() };
    assert_eq!(u.events.events().unwrap(), events);
}

#[test]
fn oversized_strings_and_lists_are_refused_on_encode() {
    let long = Message::FailHandshake(FailHandshake { reason: 0, version: vec![b'a'; 0x2001] });
    assert_eq!(encode(&[long]), Err(EncodeError::StringTooLong(0x2001)));
    let many = Message::ConnectedPlayers(vec![PlayerEntry::default(); 0x8001]);
    assert_eq!(encode(&[many]), Err(EncodeError::ListTooLong(0x8001)));
}


#[test]
fn every_event_round_trips_and_keeps_its_type_id() {
    use sw_proto::world::{
        AddVehicle, BodyMotion, CreativeMenuSettings, InventoryItem, IslandPosition, MapLabel, MapTile, MapTileItem,
        NetStats, RogueWave,
    };

    let events = vec![
        Event::ChatMessage { text: b"hello from server".to_vec(), sender: b"captain".to_vec() },
        Event::PlayerConnected { peer_id: 7, name: b"captain".to_vec(), flag_28: true, is_admin: false, is_auth: true },
        Event::PlayerDisconnected { peer_id: 8 },
        Event::SetNetStats(NetStats {
            tick_rate: 60,
            peer_id: 7,
            dword_18: 144,
            pending_updates: 5,
            dword_20: 9,
            dword_24: 20,
            ticks_behind: 3,
            dword_2c: 123,
        }),
        Event::SpawnPlayer { peer_id: 7, object_id: 0x1234, data: vec![0x11, 0x22, 0x33] },
        Event::NotifyReadyToSpawn,
        Event::SetSleep { on: true },
        Event::SetPeerTransform { peer_id: 8, position: [1.25, -2.5, 30.0], parent_ids: [0x1122, 0x3344] },
        Event::SetAnimationState { peer_id: 8, word_12: 0x1234, word_14: 0x5678, flags: [true, false, true, true] },
        Event::SetVehicleHopperLevel {
            word_10: 0x1234,
            vehicle_id: 0x1020,
            body_index: 3,
            voxel: [-2, 4, 9],
            level: 12.5,
            item_kind: 7,
        },
        Event::AddVehicle(AddVehicle {
            transform: Transform { pos: [1.5, -2.25, 3.75], rot: [0.0, 0.5, -0.5, 0.70703125] },
            edit_grid_id: b"workbench-4".to_vec(),
            custom_tooltip: b"rescue craft".to_vec(),
            edit_grid_pos: [100.0, -200.0, 300.0],
            group_id: 0x12345678,
            vehicle_id: 0x23456789,
            map_code: 2,
            is_static: true,
            is_render_vehicle: false,
            is_first_spawn: true,
            is_editable: true,
            is_invulnerable: false,
            structure: true,
        }),
        Event::RemoveVehicle { vehicle_id: 0x23456789 },
        Event::SetInitialVehicleState { vehicle_id: 41, delta: vec![1, 3, 5, 7, 9] },
        Event::DeltaUpdateVehicleState { vehicle_id: 41, delta: vec![0, 4, 0, 0, 0, 2] },
        Event::SyncVehiclePhysics { vehicle_id: 41, data: vec![0xA1, 0xB2, 0xC3] },
        Event::CreateConnection { vehicle_a: 10, voxel_a: [1, 2, 3], vehicle_b: 20, voxel_b: [-4, 5, 6] },
        Event::DestroyConnection { vehicle_id: 20, voxel: [-4, 5, 6] },
        Event::SetTrainConnectorState {
            vehicle_id: 21,
            voxel: [4, -5, 6],
            position: [12.5, -7.25, 0.5],
            axis: [0.0, 0.0, 1.0],
            attached: true,
        },
        Event::AddMapVehicle {
            vehicle_id: 22,
            position: [30.0, 40.0, -50.0],
            rotation: [0.0, 0.0, 0.5, 0.5],
            code: 2,
            is_editable: true,
            map_name: b"North Rescue".to_vec(),
            author: b"tester".to_vec(),
        },
        Event::RemoveMapVehicle { vehicle_id: 22 },
        Event::UpdateMapVehicle { vehicle_id: 22, position: [4.5, 6.5, 8.5], rotation: [0.0, 0.25, 0.5, 0.75] },
        Event::LoadTreeStates { data: vec![1, 0, 2, 0, 3] },
        Event::LoadEnvState { blobs: [vec![1], vec![2, 3], vec![4, 5, 6], vec![7], vec![8, 9], vec![10, 11]] },
        Event::LoadOilSpillStates { data: vec![0xAA, 0xBB, 0xCC] },
        Event::InitialiseIslandPositions {
            islands: vec![
                IslandPosition { x: 3, y: -4, map_x: 12.0, map_y: -16.0, float_10: -8.5 },
                IslandPosition { x: 7, y: 9, map_x: 28.0, map_y: 36.0, float_10: -12.0 },
            ],
        },
        Event::InitTile { x: 3, y: -4, name: b"data/tiles/island.xml".to_vec(), flag: true },
        Event::AddTile { x: -7, y: 8, flag: true },
        Event::RemoveTile { x: 9, y: -10 },
        Event::UpdateTileState { x: 11, y: -12, data: vec![0x21, 0x43, 0x65] },
        Event::InitialiseMapData {
            tiles: vec![MapTile {
                name: b"data/tiles/harbor.xml".to_vec(),
                qword_10: 0x1122334455667788,
                world: 1,
                x: 12,
                y: -13,
                points_28: vec![[1.0, 2.0, 3.0]],
                points_40: vec![[-4.0, 5.0, -6.0]],
                flag_88: true,
                dword_8c: 12000,
                labels: vec![MapLabel { position: [7.0, 8.0, 9.0], text: b"Dock".to_vec(), kind: 4 }],
                items_70: vec![MapTileItem {
                    position: [-1.0, -2.0, -3.0],
                    dword_28: 0x1234,
                    flag_2c: true,
                    float_30: 0.25,
                }],
            }],
            discovered: vec![[12, -13], [14, 15]],
        },
        Event::RevealTile { x: -16, y: 17 },
        Event::AddObject { object_id: 0x3344, data: vec![2, 4, 6, 8] },
        Event::RemoveObject { object_id: 0x3344 },
        Event::SyncObjectPhysics { object_id: 0x3344, data: vec![9, 7, 5, 3] },
        Event::SetTimeOfDay { value: 0x01020304 },
        Event::SetGameDate { dword_10: 12, dword_14: 7, dword_18: 2035 },
        Event::SetTimeOfDayStepping { on: false },
        Event::SetWeatherParameters { values: [0.25, 0.5, 0.75, 1.0] },
        Event::SetWeatherStepping { on: true },
        Event::UseWardrobe { peer_id: 6 },
        Event::LeaveWardrobe { peer_id: 6, data: vec![0x10, 0x20, 0x30] },
        Event::SetCurrency { dword_10: 123456, dword_14: 789 },
        Event::RespawnCharacter { peer_id: 6, position: [10.0, 20.0, 30.0] },
        Event::KillCharacter { object_id: 0x5566 },
        Event::SpawnFish {
            dword_10: 11,
            dword_14: 22,
            position: [1.5, 2.5, 3.5],
            direction: [0.25, 0.5, 0.75],
            float_3c: 0.125,
        },
        Event::SyncFish {
            fish_id: 5,
            state: 3,
            float_18: 0.25,
            float_1c: 0.5,
            heading: [0.0, 0.5, 1.0],
            timers: [180, 900, 2000],
        },
        Event::DespawnFish { fish_id: 5 },
        Event::SyncMineralDeposit { index: 12, count: 345 },
        Event::UpdateDrillRodConstraints { rod_id: 13, position: [1.0, -2.0, 3.0], rotation: [0.0, 0.5, 0.0, 0.5] },
        Event::ComponentDrillRodConstraint {
            kind: 2,
            rod_id: 14,
            vehicle_id: 15,
            body_id: 16,
            voxel: [17, -18, 19],
            flip: true,
        },
        Event::RemoveDrillRodData { record_id: 20 },
        Event::GenerateFish { peer_id: 3, vehicle_id: 21, body_id: 22, voxel: [23, 24, -25], kind: 4 },
        Event::CreateRope {
            vehicle_a: 31,
            body_a: 32,
            voxel_a: [1, 2, 3],
            vehicle_b: 41,
            body_b: 42,
            voxel_b: [-4, -5, -6],
            kind: 7,
            flags: [true, false, true, false],
        },
        Event::SyncRope { vehicle_a: 31, body_a: 32, voxel_a: [1, 2, 3], vehicle_b: 41, body_b: 42, voxel_b: [-4, -5, -6], length: 2.25 },
        Event::SpawnRogueWave(RogueWave {
            x: 12.5,
            z: -13.5,
            timer: 18000,
            state: 1,
            float_20: 0.25,
            magnitude: 0.75,
            dword_28: 0x1234,
            dword_2c: 0x5678,
        }),
        Event::SetUnlockedResearch { ids: vec![3, 17, 42] },
        Event::AddHudNotification { title: b"Warning".to_vec(), text: b"Low fuel".to_vec(), kind: 7 },
        Event::AddLocalResearch { dword_10: 1, dword_14: 2, name: b"diesel_engine".to_vec(), dword_28: 4 },
        Event::SetInventory {
            items: vec![
                InventoryItem { name: b"01_block".to_vec(), flag: true },
                InventoryItem { name: b"02_engine".to_vec(), flag: false },
            ],
        },
        Event::SetVehicleBodyMotionState {
            vehicle_id: 51,
            due_tick: 52,
            bodies: vec![
                BodyMotion::Absolute { rotation: [0.0, 0.0, 0.0, 1.0], position: [1.0, 2.0, 3.0] },
                BodyMotion::Relative { rotation: [0.0, 0.5, 0.0, 0.5], position: [4.0, 5.0, 6.0] },
                BodyMotion::Unchanged { kind: 3 },
            ],
        },
        Event::SetDynamicMotionState { object_id: 61, tick: 62, position: [1.25, 2.5, 5.0], rotation: [0.0, 0.25, 0.5, 0.75] },
        Event::SetDynamicMotionStateGroundedVehicle {
            object_id: 63,
            tick: 64,
            position: [-1.0, -2.0, -3.0],
            rotation: [0.5, 0.5, 0.5, 0.5],
            vehicle_id: 65,
            body_id: 66,
            local: [0.25, 0.5, 0.75],
        },
        Event::SetWildlifeMotionState { fish_id: 71, tick: 72, position: [7.0, 8.0, 9.0], rotation: [0.0, 0.0, 0.5, 0.5] },
        Event::UpdateDoorSealState { door: 73, vehicle_id: 74, body_id: 75, welded: true, open: false },
        Event::UpdateMagallState { voxel: [1, -2, 3], vehicle_id: 76, body_id: 77, attached: true, force: -123 },
        Event::SyncCreativeMenuSettings(CreativeMenuSettings::from_wire(std::array::from_fn(|i| i % 2 == 0))),
        Event::SetOceanWaveParams { values: [0.125, 0.25, 0.5] },
        Event::SetVehicleTooltip { vehicle_id: 81, text: b"Harbor Tug".to_vec() },
        Event::SetWildlifeEnabled { on: true },
        Event::UpdateWorkbenchInventory { qword_10: 0x1122334455667788, values: [1, 2, 3, 4, 5] },
    ];

    const EXPECTED_TYPE_IDS: &[u32] = &[
        1, 3, 4, 5, 6, 9, 10, 11, 12, 29, 43, 44, 45, 46, 47, 48, 49, 50, 55, 56, 57, 62, 65, 66, 67, 68, 69, 70, 71,
        72, 73, 77, 79, 80, 87, 88, 89, 90, 93, 96, 97, 98, 99, 100, 104, 105, 106, 110, 122, 123, 125, 128, 129, 130,
        131, 132, 133, 135, 138, 149, 164, 169, 172, 175, 176, 177, 184, 185, 194, OLD_BODY_MOTION,
    ];
    let mut type_ids = events.iter().map(Event::type_id).collect::<Vec<_>>();
    type_ids.sort_unstable();
    assert_eq!(type_ids, EXPECTED_TYPE_IDS, "the test must cover every Event variant exactly once");

    let mut non_round_trips = Vec::new();
    for event in events {
        let name = event.name();
        let item = event.to_item().expect("event encoding");
        let type_id = event.type_id();
        assert_eq!(item.type_id, type_id, "{name}: encoded item type id");
        assert_eq!(Event::type_name(item.type_id), Some(name), "{name}: registered type id");

        let mut reader = Reader::new(&item.body);
        let decoded = Event::decode_body(item.type_id, &mut reader).expect("event decoder");
        assert!(!reader.truncated(), "{name}: decoder truncated");
        assert_eq!(reader.remaining(), 0, "{name}: decoder left bytes unread");
        assert_eq!(decoded.type_id(), type_id, "{name}: decoded type id");
        if decoded != event {
            non_round_trips.push(name);
        }
    }

    eprintln!("event variants that do not round-trip: {non_round_trips:?}");
    assert_eq!(non_round_trips, [] as [&str; 0], "update the expected mismatch list after inspection");
}
