#pragma once

// io.inputs. A binding reads a column, a group of joints, or a sensor.
// A source owns all bindings sharing one physical subscription.
namespace ros_feedback {
struct MappedInputs {
    static constexpr const char* columns[] = {"position", "velocity", "effort"};
    const bool monitoring, wall_receipt;
    const double health_s;
    std::vector<std::string> order;
    bool has_ok = false, has_manual = false, has_stopped = false;
    bool has_frame = false, has_measurement = false;
    std::optional<std::string> required_frame;
    std::optional<size_t> imu_source;

    // Components are addressed by source and offset, never by a pointer into
    // a packet. A source's accepted slot can change on every alignment.
    struct Sensor {
        struct Location {
            size_t source = SIZE_MAX, offset = 0;
        };
        std::string name;
        std::vector<Location> locations;
    };
    std::vector<Sensor> sensors;

    size_t bind_sensor(const std::string& name, PyObject* spec, size_t source, size_t offset) {
        auto* length = get(spec, "size");
        require(PyLong_CheckExact(length), "invalid sensor size");
        const auto size = PyLong_AsSize_t(length);
        require(!PyErr_Occurred() && size && size <= static_cast<size_t>(PY_SSIZE_T_MAX),
                "invalid sensor size");
        auto* indices = get(spec, "indices", true);
        require(!indices || (PyList_Check(indices) && PyList_GET_SIZE(indices)),
                "expected nonempty sensor indices");
        const auto count = indices ? static_cast<size_t>(PyList_GET_SIZE(indices)) : size;
        require(count <= size && count <= SIZE_MAX - offset, "sensor size mismatch");
        const auto it = std::find_if(sensors.begin(), sensors.end(),
                                     [&](const Sensor& sensor) { return sensor.name == name; });
        auto& locations = it == sensors.end()
            ? sensors.emplace_back(Sensor{name, std::vector<Sensor::Location>(size)}).locations
            : it->locations;
        require(locations.size() == size, "inconsistent sensor size");
        for (size_t i = 0; i < count; ++i) {
            auto target = i;
            if (indices) {
                auto* item = PyList_GET_ITEM(indices, i);
                require(PyLong_CheckExact(item), "invalid sensor component index");
                target = PyLong_AsSize_t(item);
                require(!PyErr_Occurred() && target < size, "sensor component index out of range");
            }
            require(locations[target].source == SIZE_MAX, "duplicate sensor component");
            locations[target] = {source, offset + i};
        }
        return count;
    }

    struct Packet {
        Timing time;
        int64_t newest = 0;
        // Keep joint timing separate even when the IMU rides in this packet.
        int64_t imu_stamp = 0;
        std::optional<int64_t> measured;
        std::string frame;
        bool has_frame = false, stopped = true, device_ok = true, manual_takeover = false;
        std::vector<double> values;
    };

    struct Binding {
        std::optional<Stamp> stamp, publication, measurement;
        std::optional<Value> ok, manual, stopped, frame, items, name, sensor;
        struct Component {
            Value field;
            std::optional<size_t> index;
        };
        std::vector<Component> components;
        struct Column {
            size_t key, offset;
            Value field;
            double factor;
        };
        std::vector<Column> fields;
        std::vector<std::string> expected;
        std::vector<size_t> targets, permutation;
        std::vector<bool> seen;
        // Physical indices remain absolute. Identity selectors are resolved
        // afresh on each packet because a driver can reorder its rows.
        struct Selectors {
            std::vector<std::pair<size_t, size_t>> slots;
            std::vector<size_t> unused;
            std::vector<std::pair<int64_t, size_t>> ids;
            std::vector<std::pair<std::string, size_t>> names;
            std::optional<Value> id, name;

            Selectors(PyObject* entries, PyObject* skipped, size_t count, const Members& row,
                      PyObject* paths, bool array) {
                require(PyList_Check(entries) && static_cast<size_t>(PyList_GET_SIZE(entries)) == count,
                        "invalid joint selector count");
                if (skipped) {
                    require(PyList_Check(skipped) && PyList_GET_SIZE(skipped), "invalid unused input slots");
                    for (Py_ssize_t i = 0; i < PyList_GET_SIZE(skipped); ++i) {
                        auto* value = PyList_GET_ITEM(skipped, i);
                        require(PyLong_CheckExact(value), "invalid unused input slot");
                        const auto slot = PyLong_AsSize_t(value);
                        require(!PyErr_Occurred() && (unused.empty() || unused.back() < slot),
                                "invalid unused input slot");
                        unused.push_back(slot);
                    }
                }
                for (size_t dest = 0; dest < count; ++dest) {
                    auto* entry = PyList_GET_ITEM(entries, dest);
                    require(PyDict_Check(entry) && PyDict_Size(entry) == 1, "invalid joint selector");
                    if (auto* value = get(entry, "index", true)) {
                        require(PyLong_CheckExact(value), "invalid joint index");
                        slots.emplace_back(PyLong_AsSize_t(value), dest);
                        require(!PyErr_Occurred(), "invalid joint index");
                    } else if (auto* value = get(entry, "id", true)) {
                        require(PyLong_CheckExact(value), "invalid joint id");
                        const auto n = PyLong_AsLongLong(value);
                        require(!PyErr_Occurred() && n >= 0, "invalid joint id");
                        ids.emplace_back(n, dest);
                    } else names.emplace_back(text(get(entry, "name")), dest);
                }
                if (!names.empty()) name.emplace(row, text(get(paths, "name")), array);
                if (!ids.empty()) {
                    id.emplace(row, text(get(paths, "id")), array);
                    require(id->integer(), "expected integer joint id");
                }
                auto prepare = [](auto& table) {
                    std::sort(table.begin(), table.end());
                    for (size_t i = 1; i < table.size(); ++i)
                        require(table[i - 1].first != table[i].first, "duplicate joint selector");
                };
                prepare(slots);
                prepare(ids);
                prepare(names);
            }

            size_t match(const void* row, size_t slot) const {
                size_t dest = SIZE_MAX;
                auto find = [&](const auto& table, const auto& key) {
                    const auto it = std::lower_bound(table.begin(), table.end(), key,
                        [](const auto& entry, const auto& value) { return entry.first < value; });
                    if (it == table.end() || it->first != key) return;
                    require(dest == SIZE_MAX, "joint selectors match the same feedback slot");
                    dest = it->second;
                };
                if (!slots.empty()) find(slots, slot);
                if (name) find(names, name->string(row, slot));
                if (id) find(ids, id->joint_id(row, slot));
                return dest;
            }
        };
        std::optional<Selectors> selectors;
        std::optional<size_t> index;
        bool array = false, last_stopped = false, next_stopped = false;
        size_t offset = 0, size = 0;
        int64_t last = 0, next = 0;

        Binding(const Members& layout, PyObject* spec, PyObject* vendor, MappedInputs& inputs,
                size_t source, bool receipt, size_t& count, std::vector<unsigned>& coverage) {
            auto* paths = get(spec, "fields");
            if (receipt) {
                if (auto* path = get(paths, "publish_stamp", true)) publication.emplace(layout, text(path));
            } else {
                stamp.emplace(layout, text(get(paths, "stamp")));
            }
            if (auto* key = get(spec, "sensor", true)) {
                offset = count;
                size = inputs.bind_sensor(text(key), spec, source, offset);
                count += size;
                auto* field = get(spec, "field");
                if (PyList_Check(field)) {
                    require(static_cast<size_t>(PyList_GET_SIZE(field)) == size, "sensor size mismatch");
                    for (size_t i = 0; i < size; ++i) {
                        auto* part = PyList_GET_ITEM(field, i);
                        if (PyDict_Check(part)) {
                            auto* selected = get(part, "index");
                            require(PyLong_CheckExact(selected), "invalid sensor index");
                            const auto n = PyLong_AsSize_t(selected);
                            require(!PyErr_Occurred(), "invalid sensor index");
                            components.push_back({Value(layout, text(get(part, "field")), true), n});
                        } else components.push_back({Value(layout, text(part)), std::nullopt});
                    }
                } else {
                    const auto path = text(field);
                    array = is_array(layout, path);
                    require(array || size == 1, "sensor size mismatch");
                    sensor.emplace(layout, path, array);
                }
                return;
            }
            if (auto* path = get(paths, "device_ok", true)) ok.emplace(layout, text(path));
            if (auto* path = get(paths, "manual_takeover", true)) manual.emplace(layout, text(path));
            if (auto* path = get(paths, "stopped", true)) stopped.emplace(layout, text(path));
            if (auto* path = get(paths, "frame_id", true)) frame.emplace(layout, text(path));
            if (auto* path = get(paths, "meas_stamp", true)) {
                measurement.emplace(layout, text(path));
                require(measurement->source.compound(), "invalid ROS meas_stamp");
            }
            inputs.has_ok |= bool(ok);
            inputs.has_manual |= bool(manual);
            inputs.has_stopped |= bool(stopped);
            inputs.has_frame |= bool(frame);
            inputs.has_measurement |= bool(measurement);

            auto select = [&](PyObject* key) {
                expected.push_back(text(PyDict_GetItemWithError(vendor, key)));
                const auto it = std::find(inputs.order.begin(), inputs.order.end(), expected.back());
                require(it != inputs.order.end(), "unknown vendor joint");
                targets.push_back(static_cast<size_t>(it - inputs.order.begin()));
                permutation.push_back(permutation.size());
            };
            if (auto* key = get(spec, "joint", true)) {
                select(key);
                if (auto* i = get(spec, "index", true)) {
                    require(PyLong_CheckExact(i), "invalid joint index");
                    index = PyLong_AsSize_t(i);
                    require(!PyErr_Occurred(), "invalid joint index");
                    array = true;
                }
            } else {
                auto* joints = get(spec, "joints");
                require(PyList_Check(joints) && PyList_GET_SIZE(joints), "expected project joints");
                for (Py_ssize_t i = 0; i < PyList_GET_SIZE(joints); ++i) select(PyList_GET_ITEM(joints, i));
                if (auto* path = get(paths, "items", true)) items.emplace(layout, text(path), true);
                array = !items;
            }
            size = targets.size();
            seen.resize(size);
            const auto& row = items ? items->nested() : layout;
            if (auto* entries = get(spec, "selectors", true)) {
                require(!get(spec, "joint", true), "joint selectors require a joint array");
                selectors.emplace(entries, get(spec, "unused", true), size, row, paths, array);
            } else if (auto* path = get(paths, "name", true)) name.emplace(row, text(path), array);
            auto* units = get(spec, "units");
            constexpr const char* si[] = {"rad", "rad/s", "Nm"};
            for (size_t k = 0; k < 3; ++k) {
                auto* path = get(paths, columns[k], true);
                if (!path) continue;
                const auto unit = text(get(units, columns[k]));
                const bool degrees = (k == 0 && unit == "deg") || (k == 1 && unit == "deg/s");
                require(degrees || unit == si[k], "invalid feedback unit");
                for (auto target : targets) {
                    require(!(coverage[target] & (1u << k)), "duplicate joint measurement");
                    coverage[target] |= 1u << k;
                }
                fields.push_back({k, count, Value(row, text(path), array),
                                  degrees ? 3.14159265358979323846 / 180. : 1.});
                count += size;
                require(count >= size, "joint column size overflow");
            }
        }

        void read(const void* msg, Packet& packet, bool receipt, bool monitoring) {
            const auto t = stamp ? stamp->read(msg) : 0;
            next = publication ? publication->read(msg) : t;
            if (stamp || publication)
                require(next > 0 && next >= last, "unset or out-of-order sensor stamp");
            if (!receipt) {
                require(t <= packet.time.wall, "future ROS feedback");
                packet.time.stamp = std::min(packet.time.stamp, t);
                packet.newest = std::max(packet.newest, t);
            }
            if (sensor) {
                if (array) require(sensor->count(msg) == size, "sensor size mismatch");
                for (size_t i = 0; i < size; ++i) packet.values[offset + i] = sensor->number(msg, i);
                return;
            }
            if (!components.empty()) {
                for (size_t i = 0; i < size; ++i) {
                    const auto& part = components[i];
                    if (part.index)
                        require(*part.index < part.field.count(msg), "sensor index out of range");
                    packet.values[offset + i] = part.field.number(msg, part.index.value_or(0));
                }
                return;
            }
            if (ok) packet.device_ok &= ok->flag(msg);
            if (manual) packet.manual_takeover |= manual->flag(msg);
            if (!monitoring) {
                require(packet.device_ok, "device unavailable");
                require(!packet.manual_takeover, "manual takeover");
            }
            if (stopped) {
                next_stopped = stopped->flag(msg);
                packet.stopped &= next_stopped;
            }
            if (frame) {
                const auto& value = frame->string(msg);
                require(!packet.has_frame || packet.frame == value, "inconsistent frame_id");
                packet.frame = value;
                packet.has_frame = true;
            }
            if (measurement) {
                const auto value = measurement->read(msg);
                require(!packet.measured || *packet.measured == value, "inconsistent meas_stamp");
                packet.measured = value;
            }
            if (selectors) {
                require(!fields.empty(), "missing selected joint feedback");
                const auto count = items ? items->count(msg) : fields.front().field.count(msg);
                if (array) {
                    auto shape = [&](const Value& value) {
                        require(value.count(msg) == count, "feedback joint column size mismatch");
                    };
                    if (selectors->name) shape(*selectors->name);
                    if (selectors->id) shape(*selectors->id);
                    for (const auto& col : fields) shape(col.field);
                }
                require(selectors->slots.empty() || selectors->slots.back().first < count,
                        "joint feedback index out of range");
                const auto& unused = selectors->unused;
                require(unused.empty() || unused.back() < count, "unused input slot out of range");
                auto skip = unused.begin();
                std::fill(seen.begin(), seen.end(), false);
                size_t matched = 0;
                for (size_t i = 0; i < count; ++i) {
                    if (skip != unused.end() && *skip == i) {
                        ++skip;
                        continue;
                    }
                    const auto* row = items ? items->at(msg, i) : msg;
                    const auto dest = selectors->match(row, i);
                    if (dest == SIZE_MAX) continue;
                    require(!seen[dest], "duplicate selected feedback joint");
                    seen[dest] = true;
                    ++matched;
                    for (const auto& col : fields)
                        packet.values[col.offset + dest] = col.field.number(row, i) * col.factor;
                }
                require(matched == size, "missing selected feedback joint");
                return;
            }
            if (items) require(items->count(msg) == size, "feedback joint item count mismatch");
            if (array) {
                auto shape = [&](const Value& value) {
                    const auto n = value.count(msg);
                    require(index ? *index < n : n == size, "feedback joint column size mismatch");
                };
                if (name) shape(*name);
                for (auto& col : fields) shape(col.field);
            }
            if (name) std::fill(seen.begin(), seen.end(), false);
            for (size_t i = 0; i < size; ++i) {
                const auto* row = items ? items->at(msg, i) : msg;
                const auto item = index.value_or(i);
                auto& dest = permutation[i];
                if (name) {
                    const auto& actual = name->string(row, item);
                    if (actual != expected[dest]) {
                        const auto it = std::find(expected.begin(), expected.end(), actual);
                        require(it != expected.end(), "unexpected vendor joint");
                        dest = static_cast<size_t>(it - expected.begin());
                    }
                    require(!seen[dest], "duplicate vendor joint");
                    seen[dest] = true;
                }
                for (auto& col : fields)
                    packet.values[col.offset + dest] = col.field.number(row, item) * col.factor;
            }
        }
    };

    struct Source {
        ReaderBuffer& reader;
        const MappedInputs& layout;
        std::string role, topic;
        std::vector<Binding> bindings;
        // One physical reader, stamp progression and lease for the whole
        // packet. The IMU keeps the raw frame paired with the accepted joints.
        std::unique_ptr<Imu> shared_imu;
        // Three fixed slots let us validate duplicates without modifying either
        // the aligned generation or a newer packet waiting for its peers.
        Packet slots[3];
        size_t accepted = 0, pending = 0;
        double expires_at = 0;

        Source(ReaderBuffer& reader, PyObject* ep, PyObject* vendor, MappedInputs& inputs,
               size_t source, bool receipt, std::vector<unsigned>& coverage)
            : reader(reader), layout(inputs), role(text(get(ep, "role"))), topic(topic_name(ep, role)) {
            auto* specs = get(ep, "bindings");
            require(PyDict_Check(specs) && PyDict_Size(specs), "empty input bindings");
            Py_ssize_t pos = 0;
            size_t count = 0;
            PyObject *key, *spec;
            while (PyDict_Next(specs, &pos, &key, &spec))
                bindings.emplace_back(reader.message.fields, spec, vendor, inputs, source, receipt, count, coverage);
            if (auto* imu = get(ep, "shared_imu", true)) {
                require(!inputs.imu_source, "duplicate shared IMU");
                inputs.imu_source = source;
                shared_imu = std::make_unique<Imu>(reader, get(imu, "fields"), receipt, layout.monitoring);
                shared_imu->prepare(receipt, true);
            }
            for (auto& slot : slots) slot.values.resize(count);
            if (!reader.staging) reader.staging.emplace(reader.type_name);
        }

        bool push(const void* msg, double rx, int64_t wall, uint64_t seq, bool receipt) {
            require(rx > 0 && rx <= omo::monotonic() && seq > slots[pending].time.sequence,
                    "missing, repeated or future ROS feedback");
            size_t next = 0;
            while (next == accepted || next == pending) ++next;
            auto& packet = slots[next];
            // A monitor without a declared sensor clock can display ROS
            // arrival time. Its age still comes from monotonic reception.
            packet.time = {rx, receipt && !layout.wall_receipt ? 0 : wall, wall, seq};
            packet.newest = layout.wall_receipt ? wall : 0;
            packet.has_frame = false;
            packet.measured.reset();
            packet.stopped = true;
            packet.device_ok = true;
            packet.manual_takeover = false;
            bool advanced = false, duplicate = false;
            for (auto& binding : bindings) {
                binding.read(msg, packet, receipt, layout.monitoring);
                if (!binding.next) continue;
                advanced |= binding.next > binding.last;
                duplicate |= binding.next == binding.last;
            }
            if (shared_imu) {
                if (!layout.monitoring) shared_imu->check(msg);
                if (shared_imu->source) {
                    const auto t = shared_imu->source->read(msg);
                    require(t > 0 && t >= shared_imu->last, "unset or out-of-order shared IMU stamp");
                    if (!receipt) {
                        require(t <= wall, "future ROS feedback");
                        packet.imu_stamp = t;
                    }
                    advanced |= t > shared_imu->last;
                    duplicate |= t == shared_imu->last;
                    shared_imu->last = t;
                }
            }
            require(!packet.has_frame || !layout.required_frame || packet.frame == *layout.required_frame,
                    "feedback frame_id changed");
            if (duplicate) {
                require(!advanced, "repeated or out-of-order sensor stamp");
                require(packet.device_ok == slots[pending].device_ok &&
                        packet.manual_takeover == slots[pending].manual_takeover,
                        "status changed on a duplicate stamp");
                for (auto& binding : bindings)
                    require(binding.next_stopped == binding.last_stopped, "status changed on a duplicate stamp");
                return false;
            }
            for (auto& binding : bindings) {
                binding.last = binding.next;
                binding.last_stopped = binding.next_stopped;
            }
            pending = next;
            expires_at = rx + layout.health_s;
            return true;
        }
        bool observe(bool receipt) {
            const auto previous = slots[pending].time.sequence;
            if (!push(reader.message.data, reader.received, reader.stamp, reader.sequence, receipt)) return false;
            // Until all sources echo a coherent cycle, later arrivals may
            // replace staging. Preserve the previous accepted frame once.
            if (shared_imu) shared_imu->preserve(slots[accepted].time, previous);
            return true;
        }
        void seed(PyObject* entry, bool receipt) {
            double rx;
            long long wall;
            unsigned long long seq;
            PyObject* values;
            require(PyArg_ParseTuple(entry, "dLOK", &rx, &wall, &values, &seq) && seq <= reader.sequence,
                    "invalid inspection sample");
            if (reader.sequence == seq) {
                push(reader.message.data, rx, wall, seq, receipt);
            } else {
                if (!reader.staging) reader.staging.emplace(reader.type_name);
                auto& old = *reader.staging;
                require(omo_ros::write_fields(old.fields, old.data, values), "cannot restore inspection");
                push(old.data, rx, wall, seq, receipt);
            }
        }
        void start(bool receipt) {
            auto& old = slots[pending].time;
            if (reader.sequence != old.sequence && !observe(receipt)) {
                // A duplicate arrived between inspection and stream_start.
                std::swap(reader.staging->data, reader.message.data);
                reader.received = old.received;
                reader.stamp = old.wall;
                old.sequence = reader.sequence;
                Py_CLEAR(reader.snapshot);
            }
        }
    };

    std::vector<Source> sources;
    double latest_receipt = 0;
    int64_t latest_stamp = 0;
    bool stopped = true;
    const std::string* frame = nullptr;

    MappedInputs(Node& node, PyObject* entries, PyObject* config, PyObject* command,
                 const ReaderBuffer* imu, bool receipt, double health)
        : monitoring(!command), wall_receipt(monitoring && receipt &&
              get(config, "receipt_clock", true) == Py_False), health_s(health) {
        auto* names = get(config, "order");
        auto* vendor = get(config, "vendor_map");
        require(PyDict_Check(vendor) && (PyTuple_Check(names) || PyList_Check(names)) &&
                PySequence_Fast_GET_SIZE(names), "expected ordered vendor joints");
        for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(names); ++i)
            order.push_back(text(PySequence_Fast_GET_ITEM(names, i)));
        std::vector<unsigned> coverage(order.size());
        ros_live::bind_endpoints(entries, [&](size_t index, PyObject* ep) {
            require(index < node.readers.size() && node.readers[index], "invalid feedback reader");
            auto& reader = *node.readers[index];
            require(&reader != imu &&
                    std::none_of(sources.begin(), sources.end(), [&](auto& s) { return &reader == &s.reader; }),
                    "duplicate feedback reader");
            sources.emplace_back(reader, ep, vendor, *this, sources.size(), receipt, coverage);
        });
        require(!imu || !imu_source, "duplicate IMU input");
        for (auto mask : coverage) require(mask == 7, "missing joint measurement");
        for (const auto& sensor : sensors)
            for (const auto& location : sensor.locations)
                require(location.source != SIZE_MAX, "missing sensor component");
        if (monitoring) return;
        require(has_measurement || !get(command, "meas_stamp", true), "missing feedback meas_stamp");
        if (get(command, "frame_id", true)) {
            Py_ssize_t length;
            const auto* value = PyUnicode_AsUTF8AndSize(get(config, "frame_id"), &length);
            require(value && has_frame, "invalid feedback frame_id");
            required_frame.emplace(value, static_cast<size_t>(length));
        }
    }

    // The receiver reduces only timing and status across topics. Joint arrays
    // stay in their per-source slots until a policy actually asks for a sample.
    bool align(const Timing* imu, Timing& joint, int64_t& measured,
               InputTimes& inputs) {
        if (imu && !imu->sequence) return false;
        Timing oldest = sources.front().slots[sources.front().pending].time;
        oldest.sequence = 0;
        double last_rx = 0;
        int64_t last_stamp = 0;
        bool all_stopped = true;
        const std::string* id = nullptr;
        std::optional<int64_t> measurement;
        bool mixed_measurements = false, waiting_for_measurement = false;
        for (const auto& source : sources) {
            const auto& packet = source.slots[source.pending];
            const auto& t = packet.time;
            if (!t.sequence) return false;
            inputs.include(source.topic, t, source.expires_at);
            oldest.wall = std::min(oldest.wall, t.wall);
            oldest.sequence += t.sequence;
            last_rx = std::max(last_rx, t.received);
            last_stamp = std::max(last_stamp, packet.newest);
            all_stopped &= packet.stopped;
            if (packet.has_frame) {
                require(!id || *id == packet.frame, "inconsistent frame_id");
                id = &packet.frame;
            }
            if (packet.measured) {
                mixed_measurements |= measurement && measurement != packet.measured;
                waiting_for_measurement |= source.pending == source.accepted;
                measurement = packet.measured;
            }
        }
        oldest.received = inputs.received;
        oldest.stamp = inputs.stamp;
        // Several topics can echo the same device cycle. Do not mix two
        // cycles, or require unrelated sensors to change before reporting a
        // mismatch once all sources of the echoed stamp have advanced.
        if (mixed_measurements) {
            if (waiting_for_measurement) return false;
            throw std::runtime_error("inconsistent meas_stamp");
        }
        for (auto& source : sources) source.accepted = source.pending;
        joint = oldest;
        measured = measurement.value_or(oldest.stamp);
        latest_receipt = last_rx;
        latest_stamp = last_stamp;
        stopped = all_stopped;
        frame = id;
        return true;
    }

    using Ref = omo_joint::Ref;
    int64_t newest_measurement() const {
        if (!imu_source) return latest_stamp;
        const auto& source = sources[*imu_source];
        return std::max(latest_stamp, source.slots[source.accepted].imu_stamp);
    }

    PyObject* imu_entry() const {
        const auto& source = sources[*imu_source];
        const auto& t = source.slots[source.accepted].time;
        auto* data = source.pending == source.accepted
                     ? source.reader.message.data : source.shared_imu->held->data;
        return source.reader.entry(data, t.received, t.wall, t.sequence);
    }

    static bool put(PyObject* obj, const char* key, PyObject* value) {
        Ref owned(value);
        return value && PyDict_SetItemString(obj, key, value) == 0;
    }
    PyObject* handoff(const Imu* imu) const {
        Ref result(PyDict_New());
        if (!result) return nullptr;
        auto add = [&](const char* key, ReaderBuffer& reader) {
            return !reader.sequence || put(result.get(), key, reader.entry(reader.message.data,
                                           reader.received, reader.stamp, reader.sequence));
        };
        for (auto& source : sources)
            if (!add(source.role.c_str(), source.reader)) return nullptr;
        if (imu && !add("imu", imu->reader)) return nullptr;
        return result.release();
    }

    PyObject* entry(const Timing& joint, bool receipt, int64_t measured) const {
        // Match the Python ROS stamp conversion even at Unix epoch magnitudes.
        auto to_seconds = [](int64_t ns) { return ns / 1000000000 + (ns % 1000000000) * 1e-9; };
        const bool monotonic = receipt && !wall_receipt;
        Ref message(Py_BuildValue("{s:d,s:d}", "stamp", monotonic ? joint.received : to_seconds(joint.stamp),
                                  "latest_stamp", monotonic ? latest_receipt : to_seconds(latest_stamp)));
        if (!message) return nullptr;
        auto* obj = message.get();
        // Materialize per-topic timestamps only on a sample request. The
        // periodic writer never enters Python or allocates diagnostic data.
        Ref times(PyTuple_New(sources.size()));
        if (!times) return nullptr;
        for (size_t i = 0; i < sources.size(); ++i) {
            const auto& source = sources[i];
            const auto& packet = source.slots[source.accepted];
            const auto& t = packet.time;
            const auto oldest = packet.imu_stamp ? std::min(t.stamp, packet.imu_stamp) : t.stamp;
            auto* value = Py_BuildValue("(sddK)", source.topic.c_str(), t.received,
                receipt ? t.received : to_seconds(oldest), static_cast<unsigned long long>(t.sequence));
            if (!value) return nullptr;
            PyTuple_SET_ITEM(times.get(), i, value);
        }
        if (!put(obj, "_input_times", times.release())) return nullptr;
        if (has_ok || has_manual) {
            bool ok = true, manual = false;
            for (const auto& source : sources) {
                const auto& packet = source.slots[source.accepted];
                // The last coherent positions may predate a takeover on a
                // faster channel. Show the fault even before the next pair.
                const auto& latest = source.slots[source.pending];
                ok &= packet.device_ok && latest.device_ok;
                manual |= packet.manual_takeover || latest.manual_takeover;
            }
            if (has_ok && !put(obj, "device_ok", PyBool_FromLong(ok))) return nullptr;
            if (has_manual && !put(obj, "manual_takeover", PyBool_FromLong(manual))) return nullptr;
        }
        if (has_stopped && !put(obj, "stopped", PyBool_FromLong(stopped))) return nullptr;
        if (frame && !put(obj, "frame_id", PyUnicode_FromStringAndSize(frame->data(), frame->size())))
            return nullptr;
        if (has_measurement && !put(obj, "meas_stamp", Py_BuildValue("{s:i,s:i}",
            "sec", static_cast<int>(measured / 1000000000),
            "nanosec", static_cast<int>(measured % 1000000000)))) return nullptr;
        Ref names(PyList_New(order.size()));
        if (!names) return nullptr;
        for (size_t i = 0; i < order.size(); ++i) {
            auto* value = PyUnicode_FromString(order[i].c_str());
            if (!value) return nullptr;
            PyList_SET_ITEM(names.get(), i, value);
        }
        if (!put(obj, "name", names.release())) return nullptr;
        PyObject* lists[3];
        for (size_t k = 0; k < 3; ++k) {
            lists[k] = PyList_New(order.size());
            if (!put(obj, columns[k], lists[k])) return nullptr;
        }
        for (const auto& source : sources) {
            const auto& values = source.slots[source.accepted].values;
            for (const auto& binding : source.bindings) {
                for (const auto& col : binding.fields) {
                    for (size_t i = 0; i < binding.size; ++i) {
                        auto* value = PyFloat_FromDouble(values[col.offset + i]);
                        if (!value) return nullptr;
                        PyList_SET_ITEM(lists[col.key], binding.targets[i], value);
                    }
                }
            }
        }
        if (!sensors.empty()) {
            Ref measurements(PyDict_New());
            if (!measurements) return nullptr;
            for (const auto& sensor : sensors) {
                Ref readings(PyTuple_New(sensor.locations.size()));
                if (!readings) return nullptr;
                for (size_t i = 0; i < sensor.locations.size(); ++i) {
                    const auto& location = sensor.locations[i];
                    const auto& source = sources[location.source];
                    auto* value = PyFloat_FromDouble(source.slots[source.accepted].values[location.offset]);
                    if (!value) return nullptr;
                    PyTuple_SET_ITEM(readings.get(), i, value);
                }
                if (!put(measurements.get(), sensor.name.c_str(), readings.release())) return nullptr;
            }
            if (!put(obj, "measurements", measurements.release())) return nullptr;
        }
        return Py_BuildValue("(dLNK)", joint.received, static_cast<long long>(joint.wall),
                             message.release(), static_cast<unsigned long long>(joint.sequence));
    }
};
} // namespace ros_feedback
