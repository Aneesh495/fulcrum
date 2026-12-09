local csv_logger = {}
local logger_mt = { __index = csv_logger }

function csv_logger.new(headers)
  local l = {
    headers = headers or {},
    rows = {}
  }
  return setmetatable(l, logger_mt)
end

function csv_logger:log(row_data)
  local row = {}
  if #self.headers > 0 then
    for i, h in ipairs(self.headers) do
      local val = row_data[h]
      if val == nil then val = row_data[i] end
      if val == nil then val = 0.0 end
      table.insert(row, val)
    end
  else
    for _, v in ipairs(row_data) do
      table.insert(row, v)
    end
  end
  table.insert(self.rows, row)
end

local function encode_row(row)
  local fields = {}
  for i, value in ipairs(row) do
    local text = type(value) == "number" and string.format("%.8g", value) or tostring(value)
    if text:find('[,"\r\n]') then
      text = '"' .. text:gsub('"', '""') .. '"'
    end
    fields[i] = text
  end
  return table.concat(fields, ",")
end

function csv_logger:to_csv_string()
  local lines = {}
  if #self.headers > 0 then
    table.insert(lines, encode_row(self.headers))
  end

  for _, row in ipairs(self.rows) do
    table.insert(lines, encode_row(row))
  end

  return table.concat(lines, "\n")
end

function csv_logger:write_file(filepath)
  local content = self:to_csv_string()
  local f, err = io.open(filepath, "w")
  if not f then
    error(string.format("Failed to open CSV file '%s': %s", tostring(filepath), tostring(err)))
  end
  f:write(content)
  f:close()
  return true
end

return csv_logger
