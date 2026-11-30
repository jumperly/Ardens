#include "absim.hpp"
namespace absim {
bool i2c_link_adapter_t::endpoint_active(uint8_t endpoint) const
{
    return endpoint < num_endpoints && endpoints[endpoint].active;
}

void i2c_link_adapter_t::reset_endpoint(endpoint_t& endpoint)
{
    endpoint = {};
    endpoint.id = BROADCAST_ENDPOINT;
}

uint8_t i2c_link_adapter_t::attach_endpoint()
{
    if(num_endpoints >= MAX_ENDPOINTS)
        return BROADCAST_ENDPOINT;

    uint8_t id = num_endpoints++;
    auto& endpoint = endpoints[id];
    reset_endpoint(endpoint);
    endpoint.active = true;
    endpoint.id = id;
    return id;
}

void i2c_link_adapter_t::disconnect()
{
    for(uint8_t i = 0; i < num_endpoints; ++i)
    {
        detach_endpoint(i);
        reset_endpoint(endpoints[i]);
    }
    num_endpoints = 0;
    updating_lines = false;
    next_transaction_id = 1;
    reset_transport();
}

void i2c_link_adapter_t::sync_bus_lines()
{
    refresh_bus_lines();
    poll_messages();
}

void i2c_link_adapter_t::refresh_bus_lines()
{
    for(uint8_t i = 0; i < num_endpoints; ++i)
    {
        if(!endpoint_active(i))
            continue;

        uint64_t sample_cycle = 0;
        if(!endpoint_sample_cycle(i, sample_cycle))
            continue;

        bool external_scl_low = false;
        bool external_sda_low = false;
        for(uint8_t j = 0; j < num_endpoints; ++j)
        {
            if(i == j || !endpoint_active(j))
                continue;
            twi_wire_state_t drive{};
            if(!endpoint_drive_state(j, sample_cycle, drive))
                continue;
            external_scl_low = external_scl_low || drive.scl_low;
            external_sda_low = external_sda_low || drive.sda_low;
        }
        endpoint_set_external_lines(i, external_scl_low, external_sda_low);
    }
}

void i2c_link_adapter_t::update_bus_lines()
{
    if(updating_lines)
        return;
    updating_lines = true;
    refresh_bus_lines();
    poll_messages();
    refresh_bus_lines();
    updating_lines = false;
}

void i2c_link_adapter_t::on_local_start(uint8_t endpoint, bool repeated)
{
    if(!endpoint_active(endpoint))
        return;
    for(uint8_t i = 0; i < num_endpoints; ++i)
    {
        if(i != endpoint && endpoint_active(i))
            pump_endpoint(i);
    }
    auto& e = endpoints[endpoint];
    if(repeated)
    {
        i2c_message_t message;
        message.kind = i2c_message_t::kind_t::REPEATED_START;
        message.from = endpoint;
        message.transaction_id = next_transaction_id++;
        for(uint8_t target : e.targets)
        {
            if(endpoint_active(target))
            {
                message.to = target;
                send_message(message);
            }
        }
    }
    else
    {
        i2c_message_t message;
        message.kind = i2c_message_t::kind_t::START;
        message.from = endpoint;
        message.to = BROADCAST_ENDPOINT;
        message.transaction_id = next_transaction_id++;
        send_message(message);
    }
    e.targets.clear();
    poll_messages();
}

std::vector<uint8_t> i2c_link_adapter_t::route_address_targets(
    uint8_t endpoint, uint8_t address, bool& address_busy)
{
    std::vector<uint8_t> targets;
    bool general_call = address == 0;
    uint8_t nonzero_claims = 0;
    address_busy = false;
    for(uint8_t i = 0; i < num_endpoints; ++i)
    {
        if(i == endpoint || !endpoint_active(i))
            continue;
        pump_endpoint(i);

        bool claims = endpoint_claims_address(i, address, general_call);
        if(!general_call && claims)
            nonzero_claims++;

        if(endpoint_can_address(i, address, general_call))
            targets.push_back(i);
        else if(claims)
            address_busy = true;
    }

    if(!general_call && nonzero_claims != 1)
    {
        address_busy = false;
        targets.clear();
    }
    return targets;
}

void i2c_link_adapter_t::begin_request(
    endpoint_t& endpoint,
    pending_op_t op,
    std::vector<uint8_t> const& targets,
    i2c_message_t const& packet)
{
    endpoint.pending_op = op;
    endpoint.pending_transaction_id = next_transaction_id++;
    endpoint.pending_targets = targets;
    endpoint.pending_responses.clear();
    endpoint.pending_address = packet.address;
    endpoint.pending_data = packet.data;
    endpoint.pending_read = packet.read;
    endpoint.pending_master_ack = packet.master_ack;

    i2c_message_t p = packet;
    p.transaction_id = endpoint.pending_transaction_id;
    for(uint8_t target : targets)
    {
        p.to = target;
        send_message(p);
    }
}

i2c_link_adapter_t::result_t i2c_link_adapter_t::finish_request(endpoint_t& endpoint)
{
    result_t result;
    if(endpoint.pending_responses.size() < endpoint.pending_targets.size())
    {
        result.pending = true;
        return result;
    }

    for(auto const& response : endpoint.pending_responses)
    {
        result.ack = result.ack || response.ack;
        if(response.ack)
            result.data = response.data;
    }

    endpoint.pending_op = I2C_PENDING_NONE;
    endpoint.pending_transaction_id = 0;
    endpoint.pending_targets.clear();
    endpoint.pending_responses.clear();
    return result;
}

i2c_link_adapter_t::result_t i2c_link_adapter_t::request_address_ack(
    uint8_t endpoint, uint8_t address, bool read)
{
    if(!endpoint_active(endpoint))
        return {};

    auto& e = endpoints[endpoint];
    if(e.pending_op == I2C_PENDING_NONE)
    {
        bool address_busy = false;
        auto targets = route_address_targets(endpoint, address, address_busy);
        e.targets.clear();
        if(targets.empty())
        {
            if(address_busy)
            {
                result_t result;
                result.pending = true;
                return result;
            }
            return {};
        }

        i2c_message_t packet;
        packet.kind = i2c_message_t::kind_t::ADDRESS;
        packet.from = endpoint;
        packet.address = address & 0x7f;
        packet.read = read;
        packet.ack = false;
        begin_request(e, I2C_PENDING_ADDRESS, targets, packet);
    }

    poll_messages();
    auto targets = e.pending_targets;
    auto result = finish_request(e);
    if(!result.pending)
    {
        if(result.ack)
            e.targets = targets;
        else
            e.targets.clear();
    }
    return result;
}

i2c_link_adapter_t::result_t i2c_link_adapter_t::request_write_ack(
    uint8_t endpoint, uint8_t address, uint8_t data)
{
    (void)address;
    if(!endpoint_active(endpoint))
        return {};

    auto& e = endpoints[endpoint];
    if(e.pending_op == I2C_PENDING_NONE)
    {
        if(e.targets.empty())
            return {};
        i2c_message_t packet;
        packet.kind = i2c_message_t::kind_t::WRITE_BYTE;
        packet.from = endpoint;
        packet.address = address & 0x7f;
        packet.data = data;
        begin_request(e, I2C_PENDING_WRITE, e.targets, packet);
    }

    poll_messages();
    return finish_request(e);
}

i2c_link_adapter_t::result_t i2c_link_adapter_t::request_read_byte(
    uint8_t endpoint, uint8_t address, bool master_ack)
{
    (void)address;
    if(!endpoint_active(endpoint))
        return {};

    auto& e = endpoints[endpoint];
    if(e.pending_op == I2C_PENDING_NONE)
    {
        if(e.targets.empty())
            return {};
        std::vector<uint8_t> targets;
        targets.push_back(e.targets.front());
        i2c_message_t packet;
        packet.kind = i2c_message_t::kind_t::READ_REQUEST;
        packet.from = endpoint;
        packet.address = address & 0x7f;
        packet.master_ack = master_ack;
        begin_request(e, I2C_PENDING_READ, targets, packet);
    }

    poll_messages();
    return finish_request(e);
}

void i2c_link_adapter_t::on_local_stop(uint8_t endpoint)
{
    if(!endpoint_active(endpoint))
        return;

    auto& e = endpoints[endpoint];
    i2c_message_t packet;
    packet.kind = i2c_message_t::kind_t::STOP;
    packet.from = endpoint;
    packet.transaction_id = next_transaction_id++;
    for(uint8_t target : e.targets)
    {
        if(endpoint_active(target))
        {
            packet.to = target;
            send_message(packet);
        }
    }
    e.targets.clear();
    e.pending_op = I2C_PENDING_NONE;
    e.pending_targets.clear();
    e.pending_responses.clear();
    poll_messages();
}

bool i2c_link_adapter_t::drain_messages_once()
{
    bool progressed = false;
    for(uint8_t i = 0; i < num_endpoints; ++i)
    {
        if(!endpoint_active(i))
            continue;
        i2c_message_t packet;
        while(receive_message(i, packet))
        {
            handle_message(i, packet);
            progressed = true;
        }
    }
    return progressed;
}

void i2c_link_adapter_t::poll_messages()
{
    for(int i = 0; i < 20000 && drain_messages_once(); ++i)
        refresh_bus_lines();
}

void i2c_link_adapter_t::pump_endpoint(uint8_t endpoint)
{
    if(!endpoint_active(endpoint))
        return;
    auto& endpoint_state = endpoints[endpoint];
    if(endpoint_state.pumping)
        return;

    endpoint_state.pumping = true;
    for(int i = 0; i < 20000 && endpoint_needs_pump(endpoint); ++i)
    {
        refresh_bus_lines();
        endpoint_pump_cycle(endpoint);
        drain_messages_once();
    }
    refresh_bus_lines();
    endpoint_state.pumping = false;
}

void i2c_link_adapter_t::handle_message(uint8_t endpoint, i2c_message_t const& packet)
{
    if(packet.kind == i2c_message_t::kind_t::RESPONSE ||
        packet.kind == i2c_message_t::kind_t::READ_RESPONSE)
    {
        auto& e = endpoints[endpoint];
        if(e.pending_op != I2C_PENDING_NONE &&
            e.pending_transaction_id == packet.transaction_id)
            e.pending_responses.push_back(packet);
        return;
    }

    if(!endpoint_active(endpoint))
        return;

    i2c_message_t response;
    response.kind = i2c_message_t::kind_t::RESPONSE;
    response.from = endpoint;
    response.to = packet.from;
    response.address = packet.address;
    response.transaction_id = packet.transaction_id;

    switch(packet.kind)
    {
    case i2c_message_t::kind_t::START:
        break;

    case i2c_message_t::kind_t::REPEATED_START:
        endpoint_stop(endpoint);
        pump_endpoint(endpoint);
        break;

    case i2c_message_t::kind_t::ADDRESS:
        response.ack = endpoint_address(
            endpoint, packet.address, packet.read, packet.address == 0);
        if(response.ack)
            pump_endpoint(endpoint);
        send_message(response);
        break;

    case i2c_message_t::kind_t::WRITE_BYTE:
        response.ack = endpoint_write(endpoint, packet.data);
        if(response.ack)
            pump_endpoint(endpoint);
        send_message(response);
        break;

    case i2c_message_t::kind_t::READ_REQUEST:
        response.kind = i2c_message_t::kind_t::READ_RESPONSE;
        response.ack = true;
        response.data = endpoint_read(endpoint, packet.master_ack);
        pump_endpoint(endpoint);
        send_message(response);
        break;

    case i2c_message_t::kind_t::MASTER_ACK:
        break;

    case i2c_message_t::kind_t::STOP:
        endpoint_stop(endpoint);
        pump_endpoint(endpoint);
        break;

    case i2c_message_t::kind_t::ABORT:
    case i2c_message_t::kind_t::BUS_RESET:
        endpoint_stop(endpoint);
        break;

    default:
        break;
    }
}
}
